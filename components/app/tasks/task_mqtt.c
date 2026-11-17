/**
 * @file task_mqtt.c
 * @brief Publicación de telemetría por MQTT hacia el dashboard (Node-RED + Mosquitto).
 *
 * Reutiliza la conectividad WiFi ya existente (drv_wifi). Cuando el equipo está
 * conectado levanta un cliente esp-mqtt con Last Will Testament sobre el tópico
 * de estado, publica "online" (retenido) al conectar y serializa a JSON las
 * mediciones que recibe por las colas de fan-out.
 *
 * La conexión se mantiene en ambos modos de alimentación (a batería el WiFi opera
 * en modem-sleep máximo) y cada medición se publica al obtenerse.
 *
 * ts: hora de la medición en ms desde la época Unix (UTC), sincronizada por SNTP.
 * Se omite mientras la hora no esté sincronizada.
 *
 * Contrato de tópicos (device id = "agua01"):
 *   ca/agua01/estado                    -> "online"/"offline" (LWT, QoS1, retenido)
 *   ca/agua01/telemetria/sensores       -> {ts, temp_c, ph, tds_ppm, ntu, valid_temp, valid_ph, valid_tds, valid_ntu, valid}
 *   ca/agua01/telemetria/alimentacion   -> {ts, v, pct, charging, present, valid}
 *   ca/agua01/cmd/calibracion           <- {"sensor":"ph","point":4|7|10[,"ph":<pH real del buffer>]}
 *                                          | {"sensor":"tds","ec":1413} | {"sensor":"turb","point":"clear"}
 *                                          | {"sensor":"bat"[,"v":<tensión real en BAT+>]}
 *                                          | {"sensor":"ph|tds|turb|bat","action":"reset"}
 *   ca/agua01/cmd/calibracion/respuesta -> {sensor, action, point, ref, value, ok[, error]}
 *
 * Configuración del broker: por defecto MQTT_BROKER_URI_DEFAULT y las credenciales
 * de mqtt_secretos.h (no versionado). Puede sobreescribirse persistiendo en NVS
 * (namespace "mqtt_cfg") las claves "uri", "user" y "pass".
 */

#include "task_mqtt.h"
#include "app_shared.h"
#include "drv_wifi.h"

#if !__has_include("mqtt_secretos.h")
#error "Falta components/app/mqtt_secretos.h: copiar mqtt_secretos.h.ejemplo y completar las credenciales del broker"
#endif
#include "mqtt_secretos.h"

#include "mqtt_client.h"
#include "cJSON.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif_sntp.h"

#include <string.h>
#include <math.h>
#include <sys/time.h>

#define DEVICE_ID "agua01"

/* Broker por defecto: servidor RPi, resuelto por mDNS. Sobreescribible por NVS. */
#define MQTT_BROKER_URI_DEFAULT "mqtt://wq-server.local:1883"

#define TOPIC_STATUS    "ca/" DEVICE_ID "/estado"
#define TOPIC_SENSORS   "ca/" DEVICE_ID "/telemetria/sensores"
#define TOPIC_POWER     "ca/" DEVICE_ID "/telemetria/alimentacion"
#define TOPIC_CALIB     "ca/" DEVICE_ID "/cmd/calibracion"
#define TOPIC_CALIB_ACK "ca/" DEVICE_ID "/cmd/calibracion/respuesta"

#define MQTT_STATUS_OFFLINE "offline"
#define MQTT_STATUS_ONLINE  "online"

#define MQTT_WIFI_POLL_MS 1000  /* espera de la conexión WiFi antes de arrancar el cliente */

#define SNTP_SERVER          "pool.ntp.org"
#define TIME_VALID_MIN_EPOCH 1700000000 /* hora anterior a esta: no sincronizada */

#define CALIB_PH_MAX_DEV  0.5   /* desvío máximo del pH real respecto del punto nominal */
#define CALIB_BAT_V_DEF   5.0   /* tensión de referencia por defecto aplicada en BAT+ */
#define CALIB_BAT_V_MIN   3.0
#define CALIB_BAT_V_MAX   6.0

static const char *TAG = "TASK_MQTT";

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;
static bool s_client_started;
static bool s_sntp_started;

/**
 * @brief Carga la configuración del broker desde NVS, con valores por defecto.
 */
static void mqtt_load_cfg(char *uri, size_t uri_len,
                          char *user, size_t user_len,
                          char *pass, size_t pass_len)
{
    strlcpy(uri, MQTT_BROKER_URI_DEFAULT, uri_len);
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

static const char *mqtt_calib_sensor_name(calib_sensor_t sensor)
{
    switch (sensor) {
        case CALIB_SENSOR_PH:   return "ph";
        case CALIB_SENSOR_TDS:  return "tds";
        case CALIB_SENSOR_TURB: return "turb";
        case CALIB_SENSOR_BAT:  return "bat";
    }
    return "?";
}

static const char *mqtt_calib_err_text(calib_err_t err)
{
    switch (err) {
        case CALIB_ERR_NONE:    return "";
        case CALIB_ERR_SISTEMA: return "sistema en error";
        case CALIB_ERR_LECTURA: return "fallo de lectura";
        case CALIB_ERR_RANGO:   return "fuera de rango";
        case CALIB_ERR_NVS:     return "error de NVS";
    }
    return "?";
}

/**
 * @brief Interpreta un comando de calibración JSON. Devuelve false si es inválido.
 */
static bool mqtt_parse_calib(const char *data, int len, calib_cmd_t *cmd)
{
    cJSON *root = cJSON_ParseWithLength(data, len);
    if (root == NULL) {
        return false;
    }

    bool ok = false;
    const cJSON *sensor = cJSON_GetObjectItem(root, "sensor");
    const cJSON *action = cJSON_GetObjectItem(root, "action");
    const cJSON *point = cJSON_GetObjectItem(root, "point");
    const cJSON *ec = cJSON_GetObjectItem(root, "ec");
    const cJSON *ph = cJSON_GetObjectItem(root, "ph");
    const cJSON *v = cJSON_GetObjectItem(root, "v");

    if (cJSON_IsString(sensor)) {
        if (strcmp(sensor->valuestring, "ph") == 0) {
            cmd->sensor = CALIB_SENSOR_PH;
            ok = true;
        } else if (strcmp(sensor->valuestring, "tds") == 0) {
            cmd->sensor = CALIB_SENSOR_TDS;
            ok = true;
        } else if (strcmp(sensor->valuestring, "turb") == 0) {
            cmd->sensor = CALIB_SENSOR_TURB;
            ok = true;
        } else if (strcmp(sensor->valuestring, "bat") == 0) {
            cmd->sensor = CALIB_SENSOR_BAT;
            ok = true;
        }
    }

    if (ok) {
        cmd->point = 0.0f;
        cmd->ref = 0.0f;
        if (cJSON_IsString(action) && strcmp(action->valuestring, "reset") == 0) {
            cmd->action = CALIB_ACTION_RESET;
        } else {
            cmd->action = CALIB_ACTION_POINT;
            switch (cmd->sensor) {
                case CALIB_SENSOR_PH:
                    ok = cJSON_IsNumber(point) &&
                         (point->valuedouble == 4.0 || point->valuedouble == 7.0 || point->valuedouble == 10.0);
                    if (ok) {
                        cmd->point = (float)point->valuedouble;
                        cmd->ref = cmd->point;
                        if (ph != NULL) {
                            ok = cJSON_IsNumber(ph) &&
                                 fabs(ph->valuedouble - point->valuedouble) <= CALIB_PH_MAX_DEV;
                            cmd->ref = (float)ph->valuedouble;
                        }
                    }
                    break;
                case CALIB_SENSOR_TDS:
                    ok = cJSON_IsNumber(ec) && ec->valuedouble > 0.0;
                    if (ok) cmd->ref = (float)ec->valuedouble;
                    break;
                case CALIB_SENSOR_TURB:
                    ok = cJSON_IsString(point) && strcmp(point->valuestring, "clear") == 0;
                    break;
                case CALIB_SENSOR_BAT:
                    cmd->ref = CALIB_BAT_V_DEF;
                    if (v != NULL) {
                        ok = cJSON_IsNumber(v) &&
                             v->valuedouble >= CALIB_BAT_V_MIN && v->valuedouble <= CALIB_BAT_V_MAX;
                        cmd->ref = (float)v->valuedouble;
                    }
                    break;
            }
        }
    }

    cJSON_Delete(root);
    return ok;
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
    if (!mqtt_parse_calib(event->data, event->data_len, &cmd)) {
        ESP_LOGW(TAG, "Comando de calibracion invalido: %.*s", event->data_len, event->data);
        esp_mqtt_client_publish(s_client, TOPIC_CALIB_ACK, "{\"ok\":false,\"error\":\"comando invalido\"}", 0, 1, 0);
        return;
    }
    QueueHandle_t dest = (cmd.sensor == CALIB_SENSOR_BAT) ? calib_bat_queue : calib_cmd_queue;
    if (xQueueSend(dest, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de calibracion llena, comando descartado");
        esp_mqtt_client_publish(s_client, TOPIC_CALIB_ACK, "{\"ok\":false,\"error\":\"ocupado\"}", 0, 1, 0);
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

/**
 * @brief Publica un objeto JSON en un tópico y libera la cadena.
 */
static void mqtt_publish_json(const char *topic, cJSON *root, int qos)
{
    if (root == NULL) {
        return;
    }
    char *payload = cJSON_PrintUnformatted(root);
    if (payload != NULL) {
        esp_mqtt_client_publish(s_client, topic, payload, 0, qos, 0);
        cJSON_free(payload);
    }
    cJSON_Delete(root);
}

static bool mqtt_time_valid(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec >= TIME_VALID_MIN_EPOCH;
}

/**
 * @brief Agrega "ts" (ms Unix) a partir del instante monotónico de la medición.
 */
static void mqtt_add_ts(cJSON *root, int64_t t_us)
{
    if (!mqtt_time_valid()) {
        return;
    }
    struct timeval tv;
    gettimeofday(&tv, NULL);
    int64_t now_ms = (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
    int64_t age_ms = (esp_timer_get_time() - t_us) / 1000;
    cJSON_AddNumberToObject(root, "ts", (double)(now_ms - age_ms));
}

static void mqtt_publish_sensors(const sensor_data_t *s, int qos)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    mqtt_add_ts(root, s->t_us);
    cJSON_AddNumberToObject(root, "temp_c", s->temperatura_c);
    cJSON_AddNumberToObject(root, "ph", s->ph);
    cJSON_AddNumberToObject(root, "tds_ppm", s->tds_ppm);
    cJSON_AddNumberToObject(root, "ntu", s->turbidez_ntu);
    cJSON_AddBoolToObject(root, "valid_temp", s->valid_temp);
    cJSON_AddBoolToObject(root, "valid_ph", s->valid_ph);
    cJSON_AddBoolToObject(root, "valid_tds", s->valid_tds);
    cJSON_AddBoolToObject(root, "valid_ntu", s->valid_ntu);
    cJSON_AddBoolToObject(root, "valid", s->valid);
    mqtt_publish_json(TOPIC_SENSORS, root, qos);
}

static void mqtt_publish_power(const power_event_t *p, int qos)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    mqtt_add_ts(root, p->t_us);
    cJSON_AddNumberToObject(root, "v", p->battery_voltage);
    cJSON_AddNumberToObject(root, "pct", p->battery_percent);
    cJSON_AddBoolToObject(root, "charging", p->charging);
    cJSON_AddBoolToObject(root, "present", p->present);
    cJSON_AddBoolToObject(root, "valid", p->valid);
    mqtt_publish_json(TOPIC_POWER, root, qos);
}

static void mqtt_publish_calib_ack(const calib_ack_t *a)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    cJSON_AddStringToObject(root, "sensor", mqtt_calib_sensor_name(a->cmd.sensor));
    cJSON_AddStringToObject(root, "action", a->cmd.action == CALIB_ACTION_RESET ? "reset" : "point");
    cJSON_AddNumberToObject(root, "point", a->cmd.point);
    cJSON_AddNumberToObject(root, "ref", a->cmd.ref);
    cJSON_AddNumberToObject(root, "value", a->value);
    cJSON_AddBoolToObject(root, "ok", a->ok);
    if (!a->ok) {
        cJSON_AddStringToObject(root, "error", mqtt_calib_err_text(a->err));
    }
    mqtt_publish_json(TOPIC_CALIB_ACK, root, 1);
}

static void mqtt_init_client(void)
{
    static char uri[128];
    static char user[48];
    static char pass[64];
    mqtt_load_cfg(uri, sizeof(uri), user, sizeof(user), pass, sizeof(pass));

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

/**
 * @brief Arranca SNTP y el cliente MQTT la primera vez que hay WiFi.
 *        Luego el cliente se reconecta solo ante cortes de la red.
 */
static void mqtt_link_service(void)
{
    if (s_client_started || drv_wifi_get_status() != DRV_WIFI_STATUS_CONECTADO) {
        return;
    }
    if (!s_sntp_started) {
        esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(SNTP_SERVER);
        s_sntp_started = esp_netif_sntp_init(&sntp_cfg) == ESP_OK;
    }
    esp_mqtt_client_start(s_client);
    s_client_started = true;
}

static void mqtt_run(void)
{
    mqtt_link_service();

    /* Hasta arrancar el cliente se consulta el WiFi; luego solo se espera a las colas. */
    TickType_t timeout = s_client_started ? portMAX_DELAY : pdMS_TO_TICKS(MQTT_WIFI_POLL_MS);
    QueueSetMemberHandle_t member = xQueueSelectFromSet(mqtt_queue_set, timeout);

    if (member == sensor_data_mqtt_queue) {
        sensor_data_t sensors;
        if (xQueueReceive(sensor_data_mqtt_queue, &sensors, 0) == pdTRUE && s_connected) {
            mqtt_publish_sensors(&sensors, 0);
        }
    } else if (member == power_event_mqtt_queue) {
        power_event_t power;
        if (xQueueReceive(power_event_mqtt_queue, &power, 0) == pdTRUE && s_connected) {
            mqtt_publish_power(&power, 0);
        }
    } else if (member == calib_ack_queue) {
        calib_ack_t ack;
        if (xQueueReceive(calib_ack_queue, &ack, 0) == pdTRUE && s_connected) {
            mqtt_publish_calib_ack(&ack);
        }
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

    while (1) {
        mqtt_run();
    }
}
