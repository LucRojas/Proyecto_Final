/**
 * @file task_mqtt.c
 * @brief Publicación de telemetría por MQTT hacia el dashboard (Node-RED + Mosquitto).
 *
 * Reutiliza la conectividad WiFi ya existente (drv_wifi). Cuando el equipo está
 * conectado levanta un cliente esp-mqtt con Last Will Testament sobre el tópico
 * de estado, publica "online" (retenido) al conectar y serializa a JSON las
 * mediciones que recibe por las colas de fan-out.
 *
 * Contrato de tópicos (device id = "agua01"):
 *   wq/agua01/status            -> "online"/"offline" (LWT, QoS1, retenido)
 *   wq/agua01/telemetry/sensors -> {temp_c, ph, tds_ppm, ntu, valid_temp, valid_ph, valid_tds, valid_ntu, valid}
 *   wq/agua01/telemetry/power   -> {v, pct, charging, present, valid}
 *   wq/agua01/cmd/calib         <- {"sensor":"ph","point":4|7|10[,"ph":<pH real del buffer>]}
 *                                  | {"sensor":"tds","ec":1413} | {"sensor":"turb","point":"clear"}
 *                                  | {"sensor":"bat"[,"v":<tensión real en BAT+>]}
 *                                  | {"sensor":"ph|tds|turb|bat","action":"reset"}
 *   wq/agua01/cmd/calib/ack     -> {sensor, action, point, ref, value, ok[, error]}
 *
 * Configuración del broker: por defecto MQTT_BROKER_URI_DEFAULT. Puede
 * sobreescribirse persistiendo en NVS (namespace "mqtt_cfg") las claves
 * "uri", "user" y "pass".
 */

#include "task_mqtt.h"
#include "app_shared.h"
#include "drv_wifi.h"

#include "mqtt_client.h"
#include "cJSON.h"
#include "nvs.h"
#include "esp_log.h"

#include <string.h>
#include <math.h>

#define DEVICE_ID "agua01"

/* Broker por defecto (broker de desarrollo en la PC). Sobreescribible por NVS. */
#define MQTT_BROKER_URI_DEFAULT "mqtt://192.168.0.14:1883"

#define TOPIC_STATUS  "wq/" DEVICE_ID "/status"
#define TOPIC_SENSORS "wq/" DEVICE_ID "/telemetry/sensors"
#define TOPIC_POWER   "wq/" DEVICE_ID "/telemetry/power"
#define TOPIC_CALIB     "wq/" DEVICE_ID "/cmd/calib"
#define TOPIC_CALIB_ACK "wq/" DEVICE_ID "/cmd/calib/ack"

#define MQTT_STATUS_OFFLINE "offline"
#define MQTT_STATUS_ONLINE  "online"

#define MQTT_WIFI_POLL_MS 500

#define CALIB_PH_MAX_DEV  0.5   /* desvío máximo del pH real respecto del punto nominal */
#define CALIB_BAT_V_DEF   5.0   /* tensión de referencia por defecto aplicada en BAT+ */
#define CALIB_BAT_V_MIN   3.0
#define CALIB_BAT_V_MAX   6.0

static const char *TAG = "TASK_MQTT";

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;

/**
 * @brief Carga la configuración del broker desde NVS, con valores por defecto.
 */
static void mqtt_load_cfg(char *uri, size_t uri_len,
                          char *user, size_t user_len,
                          char *pass, size_t pass_len)
{
    strlcpy(uri, MQTT_BROKER_URI_DEFAULT, uri_len);
    user[0] = '\0';
    pass[0] = '\0';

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
            ESP_LOGW(TAG, "Error de MQTT");
            break;
        default:
            break;
    }
}

/**
 * @brief Publica un objeto JSON en un tópico y libera la cadena.
 */
static void mqtt_publish_json(const char *topic, cJSON *root)
{
    if (root == NULL) {
        return;
    }
    char *payload = cJSON_PrintUnformatted(root);
    if (payload != NULL) {
        esp_mqtt_client_publish(s_client, topic, payload, 0, 0, 0);
        cJSON_free(payload);
    }
    cJSON_Delete(root);
}

static void mqtt_publish_sensors(const sensor_data_t *s)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    cJSON_AddNumberToObject(root, "temp_c", s->temperatura_c);
    cJSON_AddNumberToObject(root, "ph", s->ph);
    cJSON_AddNumberToObject(root, "tds_ppm", s->tds_ppm);
    cJSON_AddNumberToObject(root, "ntu", s->turbidez_ntu);
    cJSON_AddBoolToObject(root, "valid_temp", s->valid_temp);
    cJSON_AddBoolToObject(root, "valid_ph", s->valid_ph);
    cJSON_AddBoolToObject(root, "valid_tds", s->valid_tds);
    cJSON_AddBoolToObject(root, "valid_ntu", s->valid_ntu);
    cJSON_AddBoolToObject(root, "valid", s->valid);
    mqtt_publish_json(TOPIC_SENSORS, root);
}

static void mqtt_publish_power(const power_event_t *p)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    cJSON_AddNumberToObject(root, "v", p->battery_voltage);
    cJSON_AddNumberToObject(root, "pct", p->battery_percent);
    cJSON_AddBoolToObject(root, "charging", p->charging);
    cJSON_AddBoolToObject(root, "present", p->present);
    cJSON_AddBoolToObject(root, "valid", p->valid);
    mqtt_publish_json(TOPIC_POWER, root);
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
    mqtt_publish_json(TOPIC_CALIB_ACK, root);
}

static void mqtt_start_client(void)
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
    esp_mqtt_client_start(s_client);
    ESP_LOGI(TAG, "Cliente MQTT iniciado (%s)", uri);
}

void task_mqtt(void *pvParameters)
{
    (void)pvParameters;

    /* Esperar a tener conectividad antes de arrancar el cliente. */
    while (drv_wifi_get_status() != DRV_WIFI_STATUS_CONECTADO) {
        vTaskDelay(pdMS_TO_TICKS(MQTT_WIFI_POLL_MS));
    }

    mqtt_start_client();
    if (s_client == NULL) {
        vTaskDelete(NULL);
        return;
    }

    sensor_data_t sensors;
    power_event_t power;
    calib_ack_t ack;

    while (1) {
        /* Bloquea hasta 1 s esperando una nueva medición de sensores. */
        if (xQueueReceive(sensor_data_mqtt_queue, &sensors, pdMS_TO_TICKS(1000)) == pdTRUE &&
            s_connected) {
            mqtt_publish_sensors(&sensors);
        }
        /* Chequeo no bloqueante del evento de batería. */
        if (xQueueReceive(power_event_mqtt_queue, &power, 0) == pdTRUE && s_connected) {
            mqtt_publish_power(&power);
        }
        while (xQueueReceive(calib_ack_queue, &ack, 0) == pdTRUE) {
            if (s_connected) {
                mqtt_publish_calib_ack(&ack);
            }
        }
    }
}
