/**
 * @file app_ipc.h
 * @brief Recursos de comunicación entre tareas: colas, queue set y event group (los crea app.c).
 *
 * Los tipos de los mensajes están en mensajes/.
 */

#ifndef APP_IPC_H
#define APP_IPC_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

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

/* Calibración en curso. Cada bit lo pone la tarea dueña del estado y lo consulta la otra
 * antes de empezar un punto: se calibra un sensor a la vez. */
#define CALIB_BIT_ESPERA      (1 << 5) /* task_sensor: espera de estabilidad */
#define CALIB_BIT_SESION_TEMP (1 << 6) /* task_sensor: sesión de temperatura abierta */
#define CALIB_BIT_SESION_PH   (1 << 7) /* task_sensor: sesión de pH abierta */
#define CALIB_BIT_BAT         (1 << 8) /* task_power: medición de calibración */
#define CALIB_BIT_SENSOR_ALL  (CALIB_BIT_ESPERA | CALIB_BIT_SESION_TEMP | CALIB_BIT_SESION_PH)

/* Conectividad (task_connect): WiFi asociado y con IP. task_mqtt lo espera para arrancar. */
#define CONNECT_BIT_WIFI      (1 << 9)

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

/* Estado del sistema (system_state_t) hacia task_display: buzón que escribe task_system. */
extern QueueHandle_t system_state_display_queue;

/* Buzón: cola de largo 1 que el productor actualiza con xQueueOverwrite (solo vale el último dato). */
#define APP_MAILBOX_LEN 1
#define CALIB_QUEUE_LEN 4
#define BINARY_SEM_LEN  1

/* Un queue set debe tener como largo la suma de los largos de sus miembros. */
#define MQTT_QUEUE_SET_LEN (APP_MAILBOX_LEN   /* sensor_data_mqtt_queue */    \
                          + APP_MAILBOX_LEN   /* power_event_mqtt_queue */    \
                          + CALIB_QUEUE_LEN   /* calib_ack_queue */           \
                          + APP_MAILBOX_LEN   /* calib_estado_sensor_queue */ \
                          + APP_MAILBOX_LEN   /* calib_estado_bat_queue */    \
                          + BINARY_SEM_LEN)   /* semáforo de conexión de task_mqtt */

extern QueueHandle_t calib_cmd_queue;     /* -> task_sensor */
extern QueueHandle_t calib_bat_queue;     /* -> task_power */
extern QueueHandle_t calib_ack_queue;
extern QueueHandle_t calib_estado_sensor_queue; /* task_sensor -> task_mqtt (largo 1, overwrite) */
extern QueueHandle_t calib_estado_bat_queue;    /* task_power -> task_mqtt (largo 1, overwrite) */

/* Conjunto de las colas que consume task_mqtt (sensores, batería, acks y estado de calibración). */
extern QueueSetHandle_t mqtt_queue_set;

#define DISPLAY_QUEUE_SET_LEN (APP_MAILBOX_LEN   /* sensor_data_queue */          \
                             + APP_MAILBOX_LEN   /* power_event_display_queue */  \
                             + APP_MAILBOX_LEN   /* connect_event_queue */        \
                             + APP_MAILBOX_LEN)  /* system_state_display_queue */

/* Conjunto de las colas que consume task_display: se crea antes que las tareas porque una
 * cola solo puede agregarse a un set estando vacía. */
extern QueueSetHandle_t display_queue_set;

#ifdef __cplusplus
}
#endif

#endif /* APP_IPC_H */
