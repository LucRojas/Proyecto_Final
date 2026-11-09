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
 *   wq/agua01/telemetry/sensors -> {temp_c, ph, tds_ppm, ntu, valid}
 *   wq/agua01/telemetry/power   -> {v, pct, charging, valid}
 *
 * Configuración del broker: por defecto MQTT_BROKER_URI_DEFAULT. Puede
 * sobreescribirse persistiendo en NVS (namespace "mqtt_cfg") las claves
 * "uri", "user" y "pass".
 *
 * NOTA (Fase 3): los campos tds_ppm/ntu se publican con el valor actual de
 * sensor_data_t, que hoy contiene VOLTIOS crudos. La conversión a ppm/NTU se
 * implementa en la Fase 4 (task_sensor).
 */

#include "task_mqtt.h"
#include "app_shared.h"
#include "drv_wifi.h"

#include "mqtt_client.h"
#include "cJSON.h"
#include "nvs.h"
#include "esp_log.h"

#include <string.h>

#define DEVICE_ID "agua01"

/* Broker por defecto (broker de desarrollo en la PC). Sobreescribible por NVS. */
#define MQTT_BROKER_URI_DEFAULT "mqtt://192.168.0.14:1883"

#define TOPIC_STATUS  "wq/" DEVICE_ID "/status"
#define TOPIC_SENSORS "wq/" DEVICE_ID "/telemetry/sensors"
#define TOPIC_POWER   "wq/" DEVICE_ID "/telemetry/power"

#define MQTT_STATUS_OFFLINE "offline"
#define MQTT_STATUS_ONLINE  "online"

#define MQTT_WIFI_POLL_MS 500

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

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;
    (void)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_connected = true;
            esp_mqtt_client_publish(s_client, TOPIC_STATUS, MQTT_STATUS_ONLINE, 0, 1, 1);
            ESP_LOGI(TAG, "Conectado al broker MQTT");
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
    cJSON_AddBoolToObject(root, "valid", p->valid);
    mqtt_publish_json(TOPIC_POWER, root);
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
    }
}
