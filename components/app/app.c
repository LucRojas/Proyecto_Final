/**
 * @file app.c
 * @brief Constructor de la aplicación: crea recursos compartidos y tasks.
 */

#include "app.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "msg_alim.h"
#include "msg_conexion.h"
#include "msg_calib.h"
#include "msg_sistema.h"
#include "freertos/task.h"
#include "drv_i2c.h"
#include "drv_ads1115.h"
#include "drv_power.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "task_sistema.h"
#include "task_sensor.h"
#include "task_display.h"
#include "task_alim.h"
#include "task_conexion.h"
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
#define TASK_ALIM_STACK   3584
#define TASK_ALIM_PRIO    6
#define TASK_SENSOR_STACK  4096
#define TASK_SENSOR_PRIO   5
#define TASK_SENSOR_NUCLEO 1
#define TASK_SISTEMA_STACK  4096
#define TASK_SISTEMA_PRIO   4
#define TASK_MQTT_STACK    6144
#define TASK_MQTT_PRIO     3
#define TASK_DISPLAY_STACK 4096
#define TASK_DISPLAY_PRIO  2
#define TASK_CONEXION_STACK 4096
#define TASK_CONEXION_PRIO  2

static const char *TAG = "APP";

QueueHandle_t g_queue_sensor_display;
QueueHandle_t g_queue_alim_sistema;
QueueHandle_t g_queue_conexion_display;
EventGroupHandle_t g_event_group_sistema;

QueueHandle_t g_queue_sensor_mqtt;
QueueHandle_t g_queue_alim_mqtt;
QueueHandle_t g_queue_alim_display;
QueueHandle_t g_queue_estado_display;
QueueHandle_t g_queue_estado_mqtt;
QueueHandle_t g_queue_salud;

QueueHandle_t g_queue_calib_sensor;
QueueHandle_t g_queue_calib_bat;
QueueHandle_t g_queue_calib_ack;
QueueHandle_t g_queue_calib_estado_sensor;
QueueHandle_t g_queue_calib_estado_bat;

QueueSetHandle_t g_set_mqtt;
QueueSetHandle_t g_set_display;
QueueSetHandle_t g_set_sistema;

static void app_iniciar_nvs(void)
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
static void app_requerir(bool ok, const char *recurso)
{
    if (!ok) {
        ESP_LOGE(TAG, "No se pudo crear %s (memoria insuficiente)", recurso);
        abort();
    }
}

static QueueHandle_t app_crear_queue(UBaseType_t len, UBaseType_t tam_item, const char *nombre)
{
    QueueHandle_t q = xQueueCreate(len, tam_item);
    app_requerir(q != NULL, nombre);
    return q;
}

static void app_crear_tarea(TaskFunction_t fn, const char *nombre, uint32_t stack, UBaseType_t prio,
                            BaseType_t nucleo)
{
    app_requerir(xTaskCreatePinnedToCore(fn, nombre, stack, NULL, prio, NULL, nucleo) == pdPASS, nombre);
}


void app_iniciar(void)
{
    app_iniciar_nvs();
    if (drv_power_init() != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar los GPIO de alimentacion");
    }
    if (drv_i2c_init() != ESP_OK) {
        ESP_LOGE(TAG, "Bus I2C no inicializado: ADS1115 y display sin acceso");
    }
    if (drv_ads1115_init() != ESP_OK) {
        ESP_LOGE(TAG, "ADS1115 no inicializado: sensores analogicos y bateria sin lectura");
    }

    g_queue_sensor_display = app_crear_queue(APP_BUZON_LEN, sizeof(msg_sensor_t), "sensor_data_queue");
    g_queue_alim_sistema = app_crear_queue(APP_BUZON_LEN, sizeof(msg_alim_t), "power_event_queue");
    g_queue_conexion_display = app_crear_queue(APP_BUZON_LEN, sizeof(msg_conexion_t), "connect_event_queue");
    g_event_group_sistema = xEventGroupCreate();
    app_requerir(g_event_group_sistema != NULL, "system_state_event_group");

    g_queue_sensor_mqtt = app_crear_queue(APP_BUZON_LEN, sizeof(msg_sensor_t), "sensor_data_mqtt_queue");
    g_queue_alim_mqtt = app_crear_queue(APP_BUZON_LEN, sizeof(msg_alim_t), "power_event_mqtt_queue");
    g_queue_alim_display = app_crear_queue(APP_BUZON_LEN, sizeof(msg_alim_t), "power_event_display_queue");
    g_queue_estado_display = app_crear_queue(APP_BUZON_LEN, sizeof(sistema_estado_t), "system_state_display_queue");
    g_queue_estado_mqtt = app_crear_queue(APP_BUZON_LEN, sizeof(msg_sistema_t), "system_state_mqtt_queue");
    g_queue_salud = app_crear_queue(APP_BUZON_LEN, sizeof(uint8_t), "system_salud_queue");

    g_queue_calib_sensor = app_crear_queue(CALIB_QUEUE_LEN, sizeof(calib_comando_t), "calib_cmd_queue");
    g_queue_calib_bat = app_crear_queue(CALIB_QUEUE_LEN, sizeof(calib_comando_t), "calib_bat_queue");
    g_queue_calib_ack = app_crear_queue(CALIB_QUEUE_LEN, sizeof(calib_ack_t), "calib_ack_queue");
    g_queue_calib_estado_sensor = app_crear_queue(APP_BUZON_LEN, sizeof(calib_estado_sensor_t),
                                                 "calib_estado_sensor_queue");
    g_queue_calib_estado_bat = app_crear_queue(APP_BUZON_LEN, sizeof(calib_estado_bat_t), "calib_estado_bat_queue");

    g_set_mqtt = xQueueCreateSet(MQTT_QUEUE_SET_LEN);
    app_requerir(g_set_mqtt != NULL, "mqtt_queue_set");
    app_requerir(xQueueAddToSet(g_queue_sensor_mqtt, g_set_mqtt) == pdPASS &&
                xQueueAddToSet(g_queue_alim_mqtt, g_set_mqtt) == pdPASS &&
                xQueueAddToSet(g_queue_calib_ack, g_set_mqtt) == pdPASS &&
                xQueueAddToSet(g_queue_calib_estado_sensor, g_set_mqtt) == pdPASS &&
                xQueueAddToSet(g_queue_calib_estado_bat, g_set_mqtt) == pdPASS &&
                xQueueAddToSet(g_queue_estado_mqtt, g_set_mqtt) == pdPASS,
                "mqtt_queue_set (miembros)");

    g_set_display = xQueueCreateSet(DISPLAY_QUEUE_SET_LEN);
    app_requerir(g_set_display != NULL, "display_queue_set");
    app_requerir(xQueueAddToSet(g_queue_sensor_display, g_set_display) == pdPASS &&
                xQueueAddToSet(g_queue_alim_display, g_set_display) == pdPASS &&
                xQueueAddToSet(g_queue_conexion_display, g_set_display) == pdPASS &&
                xQueueAddToSet(g_queue_estado_display, g_set_display) == pdPASS,
                "display_queue_set (miembros)");

    g_set_sistema = xQueueCreateSet(SISTEMA_QUEUE_SET_LEN);
    app_requerir(g_set_sistema != NULL, "system_queue_set");
    app_requerir(xQueueAddToSet(g_queue_alim_sistema, g_set_sistema) == pdPASS &&
                xQueueAddToSet(g_queue_salud, g_set_sistema) == pdPASS,
                "system_queue_set (miembros)");

    app_crear_tarea(task_sistema, "task_sistema", TASK_SISTEMA_STACK, TASK_SISTEMA_PRIO, tskNO_AFFINITY);
    app_crear_tarea(task_sensor, "task_sensor", TASK_SENSOR_STACK, TASK_SENSOR_PRIO, TASK_SENSOR_NUCLEO);
    app_crear_tarea(task_display, "task_display", TASK_DISPLAY_STACK, TASK_DISPLAY_PRIO, tskNO_AFFINITY);
    app_crear_tarea(task_alim, "task_alim", TASK_ALIM_STACK, TASK_ALIM_PRIO, tskNO_AFFINITY);
    app_crear_tarea(task_conexion, "task_conexion", TASK_CONEXION_STACK, TASK_CONEXION_PRIO, tskNO_AFFINITY);
    app_crear_tarea(task_mqtt, "task_mqtt", TASK_MQTT_STACK, TASK_MQTT_PRIO, tskNO_AFFINITY);
}
