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
    bool valid;
} sensor_data_t;

/**
 * @brief Mensaje publicado por task_power con el estado de la alimentación.
 */
typedef struct {
    float battery_voltage;
    uint8_t battery_percent;
    bool charging;
    bool valid;
} power_event_t;

/**
 * @brief Mensaje publicado por task_connect con el estado de conectividad WiFi.
 */
typedef struct {
    bool conectado;
    bool aprovisionando;
} connect_event_t;

/**
 * @brief Estados posibles de la máquina de estados principal (task_system).
 */
typedef enum {
    SYSTEM_STATE_ACTIVO = 0,
    SYSTEM_STATE_REPOSO,
    SYSTEM_STATE_ERROR,
} system_state_t;

#define SYSTEM_STATE_BIT_ACTIVO (1 << 0)
#define SYSTEM_STATE_BIT_REPOSO (1 << 1)
#define SYSTEM_STATE_BIT_ERROR  (1 << 2)
#define SYSTEM_STATE_BIT_ALL    (SYSTEM_STATE_BIT_ACTIVO | SYSTEM_STATE_BIT_REPOSO | SYSTEM_STATE_BIT_ERROR)

extern QueueHandle_t sensor_data_queue;
extern QueueHandle_t power_event_queue;
extern QueueHandle_t connect_event_queue;
extern EventGroupHandle_t system_state_event_group;

/* Colas de fan-out hacia task_mqtt (no interfieren con los consumidores de
 * display/system: los productores hacen un xQueueOverwrite adicional). */
extern QueueHandle_t sensor_data_mqtt_queue;
extern QueueHandle_t power_event_mqtt_queue;

#ifdef __cplusplus
}
#endif

#endif /* APP_SHARED_H */
