/**
 * @file app.c
 * @brief Constructor de la aplicación: crea recursos compartidos y tasks.
 */

#include "app.h"
#include "app_shared.h"
#include "freertos/task.h"
#include "drv_flash.h"
#include "drv_i2c.h"
#include "drv_ads1115.h"
#include "drv_power.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "task_system.h"
#include "task_sensor.h"
#include "task_display.h"
#include "task_power.h"
#include "task_connect.h"
#include "task_mqtt.h"

#define TASK_SYSTEM_STACK  4096
#define TASK_SYSTEM_PRIO   6
#define TASK_SENSOR_STACK  4096
#define TASK_SENSOR_PRIO   5
#define TASK_DISPLAY_STACK 4096
#define TASK_DISPLAY_PRIO  4
#define TASK_POWER_STACK   3584
#define TASK_POWER_PRIO    3
#define TASK_CONNECT_STACK 4096
#define TASK_CONNECT_PRIO  3
#define TASK_MQTT_STACK    6144
#define TASK_MQTT_PRIO     4

static const char *TAG = "APP";

QueueHandle_t sensor_data_queue;
QueueHandle_t power_event_queue;
QueueHandle_t connect_event_queue;
EventGroupHandle_t system_state_event_group;

QueueHandle_t sensor_data_mqtt_queue;
QueueHandle_t power_event_mqtt_queue;
QueueHandle_t power_event_display_queue;

QueueHandle_t calib_cmd_queue;
QueueHandle_t calib_bat_queue;
QueueHandle_t calib_ack_queue;
QueueHandle_t calib_estado_sensor_queue;
QueueHandle_t calib_estado_bat_queue;

QueueSetHandle_t mqtt_queue_set;

static void app_nvs_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar NVS: %s", esp_err_to_name(ret));
    }
}

void app_init(void)
{
    app_nvs_init();
    drv_flash_init();
    if (drv_power_init() != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar los GPIO de alimentacion");
    }
    drv_i2c_init();
    if (drv_ads1115_init() != ESP_OK) {
        ESP_LOGE(TAG, "ADS1115 no inicializado: sensores analogicos y bateria sin lectura");
    }

    sensor_data_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(sensor_data_t));
    power_event_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(power_event_t));
    connect_event_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(connect_event_t));
    system_state_event_group = xEventGroupCreate();

    sensor_data_mqtt_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(sensor_data_t));
    power_event_mqtt_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(power_event_t));
    power_event_display_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(power_event_t));

    calib_cmd_queue = xQueueCreate(CALIB_QUEUE_LEN, sizeof(calib_cmd_t));
    calib_bat_queue = xQueueCreate(CALIB_QUEUE_LEN, sizeof(calib_cmd_t));
    calib_ack_queue = xQueueCreate(CALIB_QUEUE_LEN, sizeof(calib_ack_t));
    calib_estado_sensor_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(calib_estado_sensor_t));
    calib_estado_bat_queue = xQueueCreate(APP_MAILBOX_LEN, sizeof(calib_estado_bat_t));

    mqtt_queue_set = xQueueCreateSet(MQTT_QUEUE_SET_LEN);
    xQueueAddToSet(sensor_data_mqtt_queue, mqtt_queue_set);
    xQueueAddToSet(power_event_mqtt_queue, mqtt_queue_set);
    xQueueAddToSet(calib_ack_queue, mqtt_queue_set);
    xQueueAddToSet(calib_estado_sensor_queue, mqtt_queue_set);
    xQueueAddToSet(calib_estado_bat_queue, mqtt_queue_set);

    xTaskCreate(task_system, "task_system", TASK_SYSTEM_STACK, NULL, TASK_SYSTEM_PRIO, NULL);
    xTaskCreate(task_sensor, "task_sensor", TASK_SENSOR_STACK, NULL, TASK_SENSOR_PRIO, NULL);
    xTaskCreate(task_display, "task_display", TASK_DISPLAY_STACK, NULL, TASK_DISPLAY_PRIO, NULL);
    xTaskCreate(task_power, "task_power", TASK_POWER_STACK, NULL, TASK_POWER_PRIO, NULL);
    xTaskCreate(task_connect, "task_connect", TASK_CONNECT_STACK, NULL, TASK_CONNECT_PRIO, NULL);
    xTaskCreate(task_mqtt, "task_mqtt", TASK_MQTT_STACK, NULL, TASK_MQTT_PRIO, NULL);
}
