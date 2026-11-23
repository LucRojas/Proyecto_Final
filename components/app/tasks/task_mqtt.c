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
 *   ca/agua01/telemetria/sensores       -> {ts, temp_c, ph, tds_ppm, ntu, tds_saturado, valida_temp, valida_ph,
 *                                           valida_tds, valida_ntu, valid} (null si la lectura falló)
 *   ca/agua01/telemetria/crudos         -> {ts, temp_cruda_c, v_ph, v_tds, v_turb} (null si la lectura falló)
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
#include "msg_alim.h"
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

#define DISPOSITIVO_ID CONFIG_DISPOSITIVO_ID

#define TOPICO_ESTADO    "ca/" DISPOSITIVO_ID "/estado"
#define TOPICO_SENSORES   "ca/" DISPOSITIVO_ID "/telemetria/sensores"
#define TOPICO_CRUDOS       "ca/" DISPOSITIVO_ID "/telemetria/crudos"
#define TOPICO_ALIM     "ca/" DISPOSITIVO_ID "/telemetria/alimentacion"
#define TOPICO_CALIB     "ca/" DISPOSITIVO_ID "/cmd/calibracion"
#define TOPICO_CALIB_ACK "ca/" DISPOSITIVO_ID "/cmd/calibracion/respuesta"
#define TOPICO_CALIB_ESTADO "ca/" DISPOSITIVO_ID "/calibracion/estado"
#define TOPICO_SISTEMA   "ca/" DISPOSITIVO_ID "/sistema"

#define MQTT_ESTADO_OFFLINE "offline"
#define MQTT_ESTADO_ONLINE  "online"


static const char *TAG = "TASK_MQTT";

static esp_mqtt_client_handle_t s_cliente;
static volatile bool s_conectado;
static SemaphoreHandle_t s_sem_conexion; /* conexión al broker: publicar el estado de calibración */

static calib_estado_sensor_t s_estado_sensor;
static calib_estado_bat_t s_estado_bat;
static bool s_hay_estado_sensor;
static bool s_hay_estado_bat;
static msg_sistema_t s_sistema;
static bool s_hay_sistema;

/**
 * @brief Carga la configuración del broker desde NVS, con valores por defecto.
 */
static void mqtt_cargar_config(char *uri, size_t uri_len,
                          char *usuario, size_t usuario_len,
                          char *clave, size_t clave_len)
{
    strlcpy(uri, CONFIG_MQTT_URI_BROKER, uri_len);
    strlcpy(usuario, MQTT_USER_DEFAULT, usuario_len);
    strlcpy(clave, MQTT_PASS_DEFAULT, clave_len);

    nvs_handle_t h;
    if (nvs_open("mqtt_cfg", NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "Sin config MQTT en NVS, usando defaults (%s)", uri);
        return;
    }

    size_t len = uri_len;
    nvs_get_str(h, "uri", uri, &len);
    len = usuario_len;
    nvs_get_str(h, "user", usuario, &len);
    len = clave_len;
    nvs_get_str(h, "pass", clave, &len);
    nvs_close(h);
}

/**
 * @brief Publica un texto JSON en un tópico y lo libera.
 */
static void mqtt_publicar(const char *topico, char *payload, int qos, int retain)
{
    if (payload == NULL) {
        return;
    }
    esp_mqtt_client_publish(s_cliente, topico, payload, 0, qos, retain);
    mqtt_json_liberar(payload);
}

static void mqtt_publicar_estado_calib(void)
{
    if (!s_conectado) {
        return;
    }
    mqtt_publicar(TOPICO_CALIB_ESTADO, mqtt_json_calib_estado(s_hay_estado_sensor ? &s_estado_sensor : NULL,
                                                          s_hay_estado_bat ? &s_estado_bat : NULL), 1, 1);
}

static void mqtt_publicar_sistema(void)
{
    if (s_conectado && s_hay_sistema) {
        mqtt_publicar(TOPICO_SISTEMA, mqtt_json_sistema(&s_sistema), 1, 1);
    }
}

static void mqtt_rechazar_calib(const calib_comando_t *cmd, calib_error_t err)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    ack.err = err;
    mqtt_publicar(TOPICO_CALIB_ACK, mqtt_json_calib_ack(&ack), 1, 0);
}

static void mqtt_atender_datos(const esp_mqtt_event_handle_t event)
{
    if (event->topic_len != (int)strlen(TOPICO_CALIB) ||
        strncmp(event->topic, TOPICO_CALIB, event->topic_len) != 0) {
        return;
    }
    if (event->current_data_offset != 0 || event->data_len != event->total_data_len) {
        ESP_LOGW(TAG, "Comando de calibracion fragmentado, descartado");
        return;
    }

    calib_comando_t cmd;
    calib_error_t err;
    if (!mqtt_json_leer_comando(event->data, event->data_len, &cmd, &err)) {
        ESP_LOGW(TAG, "Comando de calibracion invalido: %.*s", event->data_len, event->data);
        esp_mqtt_client_publish(s_cliente, TOPICO_CALIB_ACK, MQTT_JSON_COMANDO_INVALIDO, 0, 1, 0);
        return;
    }
    if (err != CALIB_ERR_NINGUNO) {
        mqtt_rechazar_calib(&cmd, err);
        return;
    }
    QueueHandle_t destino = (cmd.sensor == CALIB_SENSOR_BAT) ? g_queue_calib_bat : g_queue_calib_sensor;
    if (xQueueSend(destino, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de calibracion llena, comando descartado");
        mqtt_rechazar_calib(&cmd, CALIB_ERR_OCUPADO);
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

static void mqtt_evento_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_conectado = true;
            esp_mqtt_client_publish(s_cliente, TOPICO_ESTADO, MQTT_ESTADO_ONLINE, 0, 1, 1);
            esp_mqtt_client_subscribe(s_cliente, TOPICO_CALIB, 1);
            xSemaphoreGive(s_sem_conexion);
            ESP_LOGI(TAG, "Conectado al broker MQTT");
            break;
        case MQTT_EVENT_DATA:
            mqtt_atender_datos((esp_mqtt_event_handle_t)event_data);
            break;
        case MQTT_EVENT_DISCONNECTED:
            s_conectado = false;
            ESP_LOGW(TAG, "Desconectado del broker MQTT");
            break;
        case MQTT_EVENT_ERROR:
            mqtt_log_error(((esp_mqtt_event_handle_t)event_data)->error_handle);
            break;
        default:
            break;
    }
}

static void mqtt_iniciar_cliente(void)
{
    static char uri[128];
    static char usuario[48];
    static char clave[64];
    mqtt_cargar_config(uri, sizeof(uri), usuario, sizeof(usuario), clave, sizeof(clave));

    s_sem_conexion = xSemaphoreCreateBinary();
    xQueueAddToSet(s_sem_conexion, g_set_mqtt);

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = uri,
        .credentials.client_id = DISPOSITIVO_ID,
        .session.last_will = {
            .topic = TOPICO_ESTADO,
            .msg = MQTT_ESTADO_OFFLINE,
            .msg_len = sizeof(MQTT_ESTADO_OFFLINE) - 1,
            .qos = 1,
            .retain = 1,
        },
    };
    if (usuario[0] != '\0') {
        cfg.credentials.username = usuario;
        cfg.credentials.authentication.password = clave;
    }

    s_cliente = esp_mqtt_client_init(&cfg);
    if (s_cliente == NULL) {
        ESP_LOGE(TAG, "No se pudo inicializar el cliente MQTT");
        return;
    }
    esp_mqtt_client_register_event(s_cliente, ESP_EVENT_ANY_ID, mqtt_evento_handler, NULL);
    ESP_LOGI(TAG, "Cliente MQTT configurado (%s)", uri);
}

static void mqtt_ejecutar(void)
{
    QueueSetMemberHandle_t miembro = xQueueSelectFromSet(g_set_mqtt, portMAX_DELAY);

    if (miembro == g_queue_sensor_mqtt) {
        msg_sensor_t sensores;
        if (xQueueReceive(g_queue_sensor_mqtt, &sensores, 0) == pdTRUE && s_conectado) {
            mqtt_publicar(TOPICO_SENSORES, mqtt_json_sensores(&sensores), 0, 0);
            mqtt_publicar(TOPICO_CRUDOS, mqtt_json_crudos(&sensores), 0, 0);
        }
    } else if (miembro == g_queue_alim_mqtt) {
        msg_alim_t alim;
        if (xQueueReceive(g_queue_alim_mqtt, &alim, 0) == pdTRUE && s_conectado) {
            mqtt_publicar(TOPICO_ALIM, mqtt_json_alimentacion(&alim), 0, 0);
        }
    } else if (miembro == g_queue_calib_ack) {
        calib_ack_t ack;
        if (xQueueReceive(g_queue_calib_ack, &ack, 0) == pdTRUE && s_conectado) {
            mqtt_publicar(TOPICO_CALIB_ACK, mqtt_json_calib_ack(&ack), 1, 0);
        }
    } else if (miembro == g_queue_calib_estado_sensor) {
        if (xQueueReceive(g_queue_calib_estado_sensor, &s_estado_sensor, 0) == pdTRUE) {
            s_hay_estado_sensor = true;
            mqtt_publicar_estado_calib();
        }
    } else if (miembro == g_queue_calib_estado_bat) {
        if (xQueueReceive(g_queue_calib_estado_bat, &s_estado_bat, 0) == pdTRUE) {
            s_hay_estado_bat = true;
            mqtt_publicar_estado_calib();
        }
    } else if (miembro == g_queue_estado_mqtt) {
        if (xQueueReceive(g_queue_estado_mqtt, &s_sistema, 0) == pdTRUE) {
            s_hay_sistema = true;
            mqtt_publicar_sistema();
        }
    } else if (miembro == s_sem_conexion) {
        /* Al (re)conectar se vuelven a publicar los estados retenidos. */
        xSemaphoreTake(s_sem_conexion, 0);
        mqtt_publicar_estado_calib();
        mqtt_publicar_sistema();
    }
}

void task_mqtt(void *pvParameters)
{
    (void)pvParameters;

    mqtt_iniciar_cliente();
    if (s_cliente == NULL) {
        vTaskDelete(NULL);
        return;
    }

    /* El cliente arranca con la primera conexión WiFi; después se reconecta solo ante cortes
     * de la red. Mientras tanto las colas retienen el último dato (buzones). */
    xEventGroupWaitBits(g_event_group_sistema, CONEXION_BIT_WIFI, pdFALSE, pdTRUE, portMAX_DELAY);
    esp_mqtt_client_start(s_cliente);

    while (1) {
        mqtt_ejecutar();
    }
}
