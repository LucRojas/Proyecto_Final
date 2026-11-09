/**
 * @file app.c
 * @brief Constructor de la aplicación: crea recursos compartidos y tasks.
 */

#include "app.h"
#include "app_shared.h"
#include "freertos/task.h"
#include "drv_flash.h"
#include "drv_i2c.h"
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

QueueHandle_t sensor_data_queue;
QueueHandle_t power_event_queue;
QueueHandle_t connect_event_queue;
EventGroupHandle_t system_state_event_group;

QueueHandle_t sensor_data_mqtt_queue;
QueueHandle_t power_event_mqtt_queue;

void app_init(void)
{
    drv_flash_init();
    drv_i2c_init();

    sensor_data_queue = xQueueCreate(1, sizeof(sensor_data_t));
    power_event_queue = xQueueCreate(1, sizeof(power_event_t));
    connect_event_queue = xQueueCreate(1, sizeof(connect_event_t));
    system_state_event_group = xEventGroupCreate();

    sensor_data_mqtt_queue = xQueueCreate(1, sizeof(sensor_data_t));
    power_event_mqtt_queue = xQueueCreate(1, sizeof(power_event_t));

    xTaskCreate(task_system, "task_system", TASK_SYSTEM_STACK, NULL, TASK_SYSTEM_PRIO, NULL);
    xTaskCreate(task_sensor, "task_sensor", TASK_SENSOR_STACK, NULL, TASK_SENSOR_PRIO, NULL);
    xTaskCreate(task_display, "task_display", TASK_DISPLAY_STACK, NULL, TASK_DISPLAY_PRIO, NULL);
    xTaskCreate(task_power, "task_power", TASK_POWER_STACK, NULL, TASK_POWER_PRIO, NULL);
    xTaskCreate(task_connect, "task_connect", TASK_CONNECT_STACK, NULL, TASK_CONNECT_PRIO, NULL);
    xTaskCreate(task_mqtt, "task_mqtt", TASK_MQTT_STACK, NULL, TASK_MQTT_PRIO, NULL);
}
