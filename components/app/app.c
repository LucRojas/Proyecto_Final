/**
 * @file app.c
 * @brief Constructor de la aplicación: crea recursos compartidos y tasks.
 */

#include "app.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "msg_power.h"
#include "msg_connect.h"
#include "msg_calib.h"
#include "msg_sistema.h"
#include "freertos/task.h"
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

#include <stdlib.h>

/* Prioridades por criticidad y plazo (mayor número = mayor prioridad):
 *   power   6  VCC_DET y CHRG_EN: protección del hardware
 *   sensor  5  período fijo de 2 s (vTaskDelayUntil)
 *   system  4  reacciona a eventos, sin plazo estricto
 *   mqtt    3  la red agrega latencias de cientos de ms
 *   display 2  interfaz con el usuario
 *   connect 2  indicador de señal
 * task_sensor se fija al núcleo 1 (APP_CPU): WiFi y lwIP corren en el núcleo 0. */
#define TASK_POWER_STACK   3584
#define TASK_POWER_PRIO    6
#define TASK_SENSOR_STACK  4096
#define TASK_SENSOR_PRIO   5
#define TASK_SENSOR_NUCLEO 1
#define TASK_SYSTEM_STACK  4096
#define TASK_SYSTEM_PRIO   4
#define TASK_MQTT_STACK    6144
#define TASK_MQTT_PRIO     3
#define TASK_DISPLAY_STACK 4096
#define TASK_DISPLAY_PRIO  2
#define TASK_CONNECT_STACK 4096
#define TASK_CONNECT_PRIO  2

static const char *TAG = "APP";

QueueHandle_t sensor_data_queue;
QueueHandle_t power_event_queue;
QueueHandle_t connect_event_queue;
EventGroupHandle_t system_state_event_group;

QueueHandle_t sensor_data_mqtt_queue;
QueueHandle_t power_event_mqtt_queue;
QueueHandle_t power_event_display_queue;
QueueHandle_t system_state_display_queue;
QueueHandle_t system_state_mqtt_queue;
QueueHandle_t system_salud_queue;

QueueHandle_t calib_cmd_queue;
QueueHandle_t calib_bat_queue;
QueueHandle_t calib_ack_queue;
QueueHandle_t calib_estado_sensor_queue;
QueueHandle_t calib_estado_bat_queue;

QueueSetHandle_t mqtt_queue_set;
QueueSetHandle_t display_queue_set;
QueueSetHandle_t system_queue_set;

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

/**
 * @brief Sin un recurso de IPC o una tarea el firmware no puede operar: se reinicia el equipo.
 */
static void app_require(bool ok, const char *recurso)
{
    if (!ok) {
        ESP_LOGE(TAG, "No se pudo crear %s (memoria insuficiente)", recurso);
        abort();
    }
}

static QueueHandle_t app_queue_create(UBaseType_t len, UBaseType_t item_size, const char *nombre)
{
    QueueHandle_t q = xQueueCreate(len, item_size);
    app_require(q != NULL, nombre);
    return q;
}

static void app_task_create(TaskFunction_t fn, const char *nombre, uint32_t stack, UBaseType_t prio,
                            BaseType_t nucleo)
{
    app_require(xTaskCreatePinnedToCore(fn, nombre, stack, NULL, prio, NULL, nucleo) == pdPASS, nombre);
}


void app_init(void)
{
    app_nvs_init();
    if (drv_power_init() != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar los GPIO de alimentacion");
    }
    if (drv_i2c_init() != ESP_OK) {
        ESP_LOGE(TAG, "Bus I2C no inicializado: ADS1115 y display sin acceso");
    }
    if (drv_ads1115_init() != ESP_OK) {
        ESP_LOGE(TAG, "ADS1115 no inicializado: sensores analogicos y bateria sin lectura");
    }

    sensor_data_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(sensor_data_t), "sensor_data_queue");
    power_event_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(power_event_t), "power_event_queue");
    connect_event_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(connect_event_t), "connect_event_queue");
    system_state_event_group = xEventGroupCreate();
    app_require(system_state_event_group != NULL, "system_state_event_group");

    sensor_data_mqtt_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(sensor_data_t), "sensor_data_mqtt_queue");
    power_event_mqtt_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(power_event_t), "power_event_mqtt_queue");
    power_event_display_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(power_event_t), "power_event_display_queue");
    system_state_display_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(system_state_t), "system_state_display_queue");
    system_state_mqtt_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(msg_sistema_t), "system_state_mqtt_queue");
    system_salud_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(uint8_t), "system_salud_queue");

    calib_cmd_queue = app_queue_create(CALIB_QUEUE_LEN, sizeof(calib_cmd_t), "calib_cmd_queue");
    calib_bat_queue = app_queue_create(CALIB_QUEUE_LEN, sizeof(calib_cmd_t), "calib_bat_queue");
    calib_ack_queue = app_queue_create(CALIB_QUEUE_LEN, sizeof(calib_ack_t), "calib_ack_queue");
    calib_estado_sensor_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(calib_estado_sensor_t),
                                                 "calib_estado_sensor_queue");
    calib_estado_bat_queue = app_queue_create(APP_MAILBOX_LEN, sizeof(calib_estado_bat_t), "calib_estado_bat_queue");

    mqtt_queue_set = xQueueCreateSet(MQTT_QUEUE_SET_LEN);
    app_require(mqtt_queue_set != NULL, "mqtt_queue_set");
    app_require(xQueueAddToSet(sensor_data_mqtt_queue, mqtt_queue_set) == pdPASS &&
                xQueueAddToSet(power_event_mqtt_queue, mqtt_queue_set) == pdPASS &&
                xQueueAddToSet(calib_ack_queue, mqtt_queue_set) == pdPASS &&
                xQueueAddToSet(calib_estado_sensor_queue, mqtt_queue_set) == pdPASS &&
                xQueueAddToSet(calib_estado_bat_queue, mqtt_queue_set) == pdPASS &&
                xQueueAddToSet(system_state_mqtt_queue, mqtt_queue_set) == pdPASS,
                "mqtt_queue_set (miembros)");

    display_queue_set = xQueueCreateSet(DISPLAY_QUEUE_SET_LEN);
    app_require(display_queue_set != NULL, "display_queue_set");
    app_require(xQueueAddToSet(sensor_data_queue, display_queue_set) == pdPASS &&
                xQueueAddToSet(power_event_display_queue, display_queue_set) == pdPASS &&
                xQueueAddToSet(connect_event_queue, display_queue_set) == pdPASS &&
                xQueueAddToSet(system_state_display_queue, display_queue_set) == pdPASS,
                "display_queue_set (miembros)");

    system_queue_set = xQueueCreateSet(SYSTEM_QUEUE_SET_LEN);
    app_require(system_queue_set != NULL, "system_queue_set");
    app_require(xQueueAddToSet(power_event_queue, system_queue_set) == pdPASS &&
                xQueueAddToSet(system_salud_queue, system_queue_set) == pdPASS,
                "system_queue_set (miembros)");

    app_task_create(task_system, "task_system", TASK_SYSTEM_STACK, TASK_SYSTEM_PRIO, tskNO_AFFINITY);
    app_task_create(task_sensor, "task_sensor", TASK_SENSOR_STACK, TASK_SENSOR_PRIO, TASK_SENSOR_NUCLEO);
    app_task_create(task_display, "task_display", TASK_DISPLAY_STACK, TASK_DISPLAY_PRIO, tskNO_AFFINITY);
    app_task_create(task_power, "task_power", TASK_POWER_STACK, TASK_POWER_PRIO, tskNO_AFFINITY);
    app_task_create(task_connect, "task_connect", TASK_CONNECT_STACK, TASK_CONNECT_PRIO, tskNO_AFFINITY);
    app_task_create(task_mqtt, "task_mqtt", TASK_MQTT_STACK, TASK_MQTT_PRIO, tskNO_AFFINITY);
}
