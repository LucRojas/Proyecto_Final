/**
 * @file app_shared.h
 * @brief Tipos de mensajes y recursos de IPC compartidos entre app.c y las tasks.
 */

#ifndef APP_SHARED_H
#define APP_SHARED_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_sensor con la última medición de todos los sensores.
 */
typedef struct {
    float temperatura_c;
    float ph;
    float tds_ppm;
    float turbidez_ntu;
    bool valid_temp;
    bool valid_ph;
    bool valid_tds;
    bool valid_ntu;
    bool valid; /* AND de los valid_* */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} sensor_data_t;

/**
 * @brief Mensaje publicado por task_power con el estado de la alimentación.
 */
typedef struct {
    float battery_voltage;
    uint8_t battery_percent;
    bool charging;
    bool present; /* tensión dentro del rango de una celda: hay batería conectada */
    bool valid;   /* lectura del ADC exitosa */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} power_event_t;

/**
 * @brief Mensaje publicado por task_connect con el estado de conectividad WiFi.
 */
typedef struct {
    bool conectado;
    bool aprovisionando;
    uint8_t senal; /* nivel de señal 0..3 (0 sin conexión) */
} connect_event_t;

/**
 * @brief Sensor destino de un comando de calibración.
 */
typedef enum {
    CALIB_SENSOR_PH = 0,
    CALIB_SENSOR_TDS,
    CALIB_SENSOR_TURB,
    CALIB_SENSOR_BAT,
} calib_sensor_t;

typedef enum {
    CALIB_ACTION_POINT = 0,
    CALIB_ACTION_RESET,
} calib_action_t;

typedef enum {
    CALIB_ERR_NONE = 0,
    CALIB_ERR_SISTEMA,   /* sistema en ERROR: no se calibra */
    CALIB_ERR_LECTURA,   /* fallo de lectura del canal */
    CALIB_ERR_RANGO,     /* resultado fuera de los límites de validación */
    CALIB_ERR_NVS,       /* no se pudo persistir */
} calib_err_t;

/**
 * @brief Comando de calibración (desde MQTT o, a futuro, un botón).
 *
 * point: pH -> punto nominal del buffer (4, 7, 10); resto -> sin uso.
 * ref:   pH -> pH real del buffer a la temperatura actual; TDS -> EC de la solución (uS/cm);
 *        batería -> tensión real aplicada en BAT+ (V); turbidez -> sin uso.
 */
typedef struct {
    calib_sensor_t sensor;
    calib_action_t action;
    float point;
    float ref;
} calib_cmd_t;

/**
 * @brief Resultado de un comando de calibración.
 *
 * value: pH/turbidez -> tensión guardada (V); TDS -> constante K; batería -> factor de calibración.
 */
typedef struct {
    calib_cmd_t cmd;
    float value;
    bool ok;
    calib_err_t err;
} calib_ack_t;

/**
 * @brief Estados posibles de la máquina de estados principal (task_system).
 */
typedef enum {
    SYSTEM_STATE_ACTIVO = 0,
    SYSTEM_STATE_BAT_BAJA,
    SYSTEM_STATE_ERROR,
} system_state_t;

#define SYSTEM_STATE_BIT_ACTIVO (1 << 0)
#define SYSTEM_STATE_BIT_BAT_BAJA (1 << 1)
#define SYSTEM_STATE_BIT_ERROR  (1 << 2)
#define SYSTEM_STATE_BIT_ALL    (SYSTEM_STATE_BIT_ACTIVO | SYSTEM_STATE_BIT_BAT_BAJA | SYSTEM_STATE_BIT_ERROR)

/* Fuente de alimentación (independiente del estado): con batería opera en bajo consumo. */
#define SYSTEM_ALIM_BIT_EXTERNA (1 << 3)
#define SYSTEM_ALIM_BIT_BATERIA (1 << 4)
#define SYSTEM_ALIM_BIT_ALL     (SYSTEM_ALIM_BIT_EXTERNA | SYSTEM_ALIM_BIT_BATERIA)

extern QueueHandle_t sensor_data_queue;
extern QueueHandle_t power_event_queue;
extern QueueHandle_t connect_event_queue;
extern EventGroupHandle_t system_state_event_group;

/* Colas de fan-out hacia task_mqtt (no interfieren con los consumidores de
 * display/system: los productores hacen un xQueueOverwrite adicional). */
extern QueueHandle_t sensor_data_mqtt_queue;
extern QueueHandle_t power_event_mqtt_queue;

/* Fan-out de batería hacia task_display (power_event_queue la consume task_system). */
extern QueueHandle_t power_event_display_queue;

#define CALIB_QUEUE_LEN 4

extern QueueHandle_t calib_cmd_queue;     /* -> task_sensor */
extern QueueHandle_t calib_bat_queue;     /* -> task_power */
extern QueueHandle_t calib_ack_queue;

/* Conjunto de las colas que consume task_mqtt (sensores, batería y acks). */
extern QueueSetHandle_t mqtt_queue_set;

#ifdef __cplusplus
}
#endif

#endif /* APP_SHARED_H */
