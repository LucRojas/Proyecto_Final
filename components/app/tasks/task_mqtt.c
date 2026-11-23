/**
 * @file task_mqtt.c
 * @brief Publicación de telemetría por MQTT hacia el dashboard (Node-RED + Mosquitto).
 *
 * Reutiliza la conectividad WiFi ya existente (srv_wifi). Cuando el equipo está
 * conectado levanta un cliente esp-mqtt con Last Will Testament sobre el tópico
 * de estado, publica "online" (retenido) al conectar y serializa a JSON las
 * mediciones que recibe por las colas de fan-out.
 *
 * La conexión se mantiene en ambos modos de alimentación (a batería el WiFi opera
 * en modem-sleep máximo) y cada medición se publica al obtenerse.
 *
 * ts: hora de la medición en ms desde la época Unix (UTC), sincronizada por SNTP (srv_hora).
 * Se omite mientras la hora no esté sincronizada.
 *
 * Contrato de tópicos (device id = CONFIG_DISPOSITIVO_ID, por defecto "agua01"):
 *   ca/agua01/estado                    -> "online"/"offline" (LWT, QoS1, retenido)
 *   ca/agua01/telemetria/sensores       -> {ts, temp_c, ph, tds_ppm, ntu, tds_saturado, valid_temp, valid_ph,
 *                                           valid_tds, valid_ntu, valid} (null si la lectura falló)
 *   ca/agua01/telemetria/crudos         -> {ts, temp_raw_c, v_ph, v_tds, v_turb} (null si la lectura falló)
 *   ca/agua01/telemetria/alimentacion   -> {ts, v, pct, charging, present, valid}
 *   ca/agua01/cmd/calibracion           <- {"sensor":"temp","point":"bajo"} | {"sensor":"temp","point":"alto","ref":39.6}
 *                                          | {"sensor":"ph","point":4|7|10} | {"sensor":"tds","ec":1413}
 *                                          | {"sensor":"turb","point":"clear"} | {"sensor":"bat"[,"v":5.02]}
 *                                          | {"sensor":"<sensor>","action":"reset"|"cancel"} (cancel: no en bat)
 *   ca/agua01/cmd/calibracion/respuesta -> {sensor, action, point, estado:"esperando"}
 *                                          | {sensor, action, point, ok, value[, error][, datos del sensor]}
 *   ca/agua01/calibracion/estado        -> constantes y sesión abierta por sensor (QoS1, retenido)
 *   ca/agua01/sistema                   -> {estado, alimentacion, fallas[]} (QoS1, retenido)
 *
 * Contrato completo: 04-LinuxEmbebido/calibracion/06_almacenamiento_y_contrato.md.
 *
 * Configuración del broker: por defecto CONFIG_MQTT_URI_BROKER (menuconfig) y las credenciales
 * de mqtt_secretos.h (no versionado). Puede sobreescribirse persistiendo en NVS
 * (namespace "mqtt_cfg") las claves "uri", "user" y "pass".
 */

#include "task_mqtt.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "msg_power.h"
#include "msg_calib.h"
#include "msg_sistema.h"
#include "mqtt_json.h"

#if !__has_include("mqtt_secretos.h")
#error "Falta components/app/mqtt_secretos.h: copiar mqtt_secretos.h.ejemplo y completar las credenciales del broker"
#endif
#include "mqtt_secretos.h"

#include "freertos/semphr.h"
#include "mqtt_client.h"
#include "nvs.h"
#include "esp_log.h"

#include <string.h>

#define DEVICE_ID CONFIG_DISPOSITIVO_ID

#define TOPIC_STATUS    "ca/" DEVICE_ID "/estado"
#define TOPIC_SENSORS   "ca/" DEVICE_ID "/telemetria/sensores"
#define TOPIC_RAW       "ca/" DEVICE_ID "/telemetria/crudos"
#define TOPIC_POWER     "ca/" DEVICE_ID "/telemetria/alimentacion"
#define TOPIC_CALIB     "ca/" DEVICE_ID "/cmd/calibracion"
#define TOPIC_CALIB_ACK "ca/" DEVICE_ID "/cmd/calibracion/respuesta"
#define TOPIC_CALIB_EST "ca/" DEVICE_ID "/calibracion/estado"
#define TOPIC_SISTEMA   "ca/" DEVICE_ID "/sistema"

#define MQTT_STATUS_OFFLINE "offline"
#define MQTT_STATUS_ONLINE  "online"


static const char *TAG = "TASK_MQTT";

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;
static SemaphoreHandle_t s_conn_sem; /* conexión al broker: publicar el estado de calibración */

static calib_estado_sensor_t s_estado_sensor;
static calib_estado_bat_t s_estado_bat;
static bool s_has_estado_sensor;
static bool s_has_estado_bat;
static msg_sistema_t s_sistema;
static bool s_has_sistema;

/**
 * @brief Carga la configuración del broker desde NVS, con valores por defecto.
 */
static void mqtt_load_cfg(char *uri, size_t uri_len,
                          char *user, size_t user_len,
                          char *pass, size_t pass_len)
{
    strlcpy(uri, CONFIG_MQTT_URI_BROKER, uri_len);
    strlcpy(user, MQTT_USER_DEFAULT, user_len);
    strlcpy(pass, MQTT_PASS_DEFAULT, pass_len);

    nvs_handle_t h;
    if (nvs_open("mqtt_cfg", NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "Sin config MQTT en NVS, usando defaults (%s)", uri);
        return;
    }

    size_t len = uri_len;
    nvs_get_str(h, "uri", uri, &len);
    len = user_len;
    nvs_get_str(h, "user", user, &len);
    len = pass_len;
    nvs_get_str(h, "pass", pass, &len);
    nvs_close(h);
}

/**
 * @brief Publica un texto JSON en un tópico y lo libera.
 */
static void mqtt_publicar(const char *topic, char *payload, int qos, int retain)
{
    if (payload == NULL) {
        return;
    }
    esp_mqtt_client_publish(s_client, topic, payload, 0, qos, retain);
    mqtt_json_liberar(payload);
}

static void mqtt_publicar_estado_calib(void)
{
    if (!s_connected) {
        return;
    }
    mqtt_publicar(TOPIC_CALIB_EST, mqtt_json_calib_estado(s_has_estado_sensor ? &s_estado_sensor : NULL,
                                                          s_has_estado_bat ? &s_estado_bat : NULL), 1, 1);
}

static void mqtt_publicar_sistema(void)
{
    if (s_connected && s_has_sistema) {
        mqtt_publicar(TOPIC_SISTEMA, mqtt_json_sistema(&s_sistema), 1, 1);
    }
}

static void mqtt_reject_calib(const calib_cmd_t *cmd, calib_err_t err)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    ack.err = err;
    mqtt_publicar(TOPIC_CALIB_ACK, mqtt_json_calib_ack(&ack), 1, 0);
}

static void mqtt_handle_data(const esp_mqtt_event_handle_t event)
{
    if (event->topic_len != (int)strlen(TOPIC_CALIB) ||
        strncmp(event->topic, TOPIC_CALIB, event->topic_len) != 0) {
        return;
    }
    if (event->current_data_offset != 0 || event->data_len != event->total_data_len) {
        ESP_LOGW(TAG, "Comando de calibracion fragmentado, descartado");
        return;
    }

    calib_cmd_t cmd;
    calib_err_t err;
    if (!mqtt_json_parse_calib(event->data, event->data_len, &cmd, &err)) {
        ESP_LOGW(TAG, "Comando de calibracion invalido: %.*s", event->data_len, event->data);
        esp_mqtt_client_publish(s_client, TOPIC_CALIB_ACK, MQTT_JSON_COMANDO_INVALIDO, 0, 1, 0);
        return;
    }
    if (err != CALIB_ERR_NONE) {
        mqtt_reject_calib(&cmd, err);
        return;
    }
    QueueHandle_t dest = (cmd.sensor == CALIB_SENSOR_BAT) ? calib_bat_queue : calib_cmd_queue;
    if (xQueueSend(dest, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de calibracion llena, comando descartado");
        mqtt_reject_calib(&cmd, CALIB_ERR_OCUPADO);
    }
}

static void mqtt_log_error(const esp_mqtt_error_codes_t *err)
{
    if (err->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
        const char *motivo = "?";
        switch (err->connect_return_code) {
            case MQTT_CONNECTION_REFUSE_PROTOCOL:           motivo = "protocolo no soportado"; break;
            case MQTT_CONNECTION_REFUSE_ID_REJECTED:        motivo = "client id rechazado"; break;
            case MQTT_CONNECTION_REFUSE_SERVER_UNAVAILABLE: motivo = "servidor no disponible"; break;
            case MQTT_CONNECTION_REFUSE_BAD_USERNAME:       motivo = "usuario o contrasena incorrectos"; break;
            case MQTT_CONNECTION_REFUSE_NOT_AUTHORIZED:     motivo = "no autorizado"; break;
            default: break;
        }
        ESP_LOGW(TAG, "Broker rechazo la conexion: %s", motivo);
    } else if (err->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
        ESP_LOGW(TAG, "Error de transporte MQTT (esp-tls 0x%x, errno %d)",
                 err->esp_tls_last_esp_err, err->esp_transport_sock_errno);
    } else {
        ESP_LOGW(TAG, "Error de MQTT (tipo %d)", err->error_type);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_connected = true;
            esp_mqtt_client_publish(s_client, TOPIC_STATUS, MQTT_STATUS_ONLINE, 0, 1, 1);
            esp_mqtt_client_subscribe(s_client, TOPIC_CALIB, 1);
            xSemaphoreGive(s_conn_sem);
            ESP_LOGI(TAG, "Conectado al broker MQTT");
            break;
        case MQTT_EVENT_DATA:
            mqtt_handle_data((esp_mqtt_event_handle_t)event_data);
            break;
        case MQTT_EVENT_DISCONNECTED:
            s_connected = false;
            ESP_LOGW(TAG, "Desconectado del broker MQTT");
            break;
        case MQTT_EVENT_ERROR:
            mqtt_log_error(((esp_mqtt_event_handle_t)event_data)->error_handle);
            break;
        default:
            break;
    }
}

static void mqtt_init_client(void)
{
    static char uri[128];
    static char user[48];
    static char pass[64];
    mqtt_load_cfg(uri, sizeof(uri), user, sizeof(user), pass, sizeof(pass));

    s_conn_sem = xSemaphoreCreateBinary();
    xQueueAddToSet(s_conn_sem, mqtt_queue_set);

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = uri,
        .credentials.client_id = DEVICE_ID,
        .session.last_will = {
            .topic = TOPIC_STATUS,
            .msg = MQTT_STATUS_OFFLINE,
            .msg_len = sizeof(MQTT_STATUS_OFFLINE) - 1,
            .qos = 1,
            .retain = 1,
        },
    };
    if (user[0] != '\0') {
        cfg.credentials.username = user;
        cfg.credentials.authentication.password = pass;
    }

    s_client = esp_mqtt_client_init(&cfg);
    if (s_client == NULL) {
        ESP_LOGE(TAG, "No se pudo inicializar el cliente MQTT");
        return;
    }
    esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    ESP_LOGI(TAG, "Cliente MQTT configurado (%s)", uri);
}

static void mqtt_run(void)
{
    QueueSetMemberHandle_t member = xQueueSelectFromSet(mqtt_queue_set, portMAX_DELAY);

    if (member == sensor_data_mqtt_queue) {
        sensor_data_t sensors;
        if (xQueueReceive(sensor_data_mqtt_queue, &sensors, 0) == pdTRUE && s_connected) {
            mqtt_publicar(TOPIC_SENSORS, mqtt_json_sensores(&sensors), 0, 0);
            mqtt_publicar(TOPIC_RAW, mqtt_json_crudos(&sensors), 0, 0);
        }
    } else if (member == power_event_mqtt_queue) {
        power_event_t power;
        if (xQueueReceive(power_event_mqtt_queue, &power, 0) == pdTRUE && s_connected) {
            mqtt_publicar(TOPIC_POWER, mqtt_json_alimentacion(&power), 0, 0);
        }
    } else if (member == calib_ack_queue) {
        calib_ack_t ack;
        if (xQueueReceive(calib_ack_queue, &ack, 0) == pdTRUE && s_connected) {
            mqtt_publicar(TOPIC_CALIB_ACK, mqtt_json_calib_ack(&ack), 1, 0);
        }
    } else if (member == calib_estado_sensor_queue) {
        if (xQueueReceive(calib_estado_sensor_queue, &s_estado_sensor, 0) == pdTRUE) {
            s_has_estado_sensor = true;
            mqtt_publicar_estado_calib();
        }
    } else if (member == calib_estado_bat_queue) {
        if (xQueueReceive(calib_estado_bat_queue, &s_estado_bat, 0) == pdTRUE) {
            s_has_estado_bat = true;
            mqtt_publicar_estado_calib();
        }
    } else if (member == system_state_mqtt_queue) {
        if (xQueueReceive(system_state_mqtt_queue, &s_sistema, 0) == pdTRUE) {
            s_has_sistema = true;
            mqtt_publicar_sistema();
        }
    } else if (member == s_conn_sem) {
        /* Al (re)conectar se vuelven a publicar los estados retenidos. */
        xSemaphoreTake(s_conn_sem, 0);
        mqtt_publicar_estado_calib();
        mqtt_publicar_sistema();
    }
}

void task_mqtt(void *pvParameters)
{
    (void)pvParameters;

    mqtt_init_client();
    if (s_client == NULL) {
        vTaskDelete(NULL);
        return;
    }

    /* El cliente arranca con la primera conexión WiFi; después se reconecta solo ante cortes
     * de la red. Mientras tanto las colas retienen el último dato (buzones). */
    xEventGroupWaitBits(system_state_event_group, CONNECT_BIT_WIFI, pdFALSE, pdTRUE, portMAX_DELAY);
    esp_mqtt_client_start(s_client);

    while (1) {
        mqtt_run();
    }
}
