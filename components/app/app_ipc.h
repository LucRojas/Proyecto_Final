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

#define SISTEMA_BIT_ACTIVO (1 << 0)
#define SISTEMA_BIT_BAT_BAJA (1 << 1)
#define SISTEMA_BIT_ERROR  (1 << 2)
#define SISTEMA_BIT_ALL    (SISTEMA_BIT_ACTIVO | SISTEMA_BIT_BAT_BAJA | SISTEMA_BIT_ERROR)

/* Calibración en curso. Cada bit lo pone la tarea dueña del estado y lo consulta la otra
 * antes de empezar un punto: se calibra un sensor a la vez. */
#define CALIB_BIT_ESPERA      (1 << 5) /* task_sensor: espera de estabilidad */
#define CALIB_BIT_SESION_TEMP (1 << 6) /* task_sensor: sesión de temperatura abierta */
#define CALIB_BIT_SESION_PH   (1 << 7) /* task_sensor: sesión de pH abierta */
#define CALIB_BIT_BAT         (1 << 8) /* task_alim: medición de calibración */
#define CALIB_BIT_SENSOR_ALL  (CALIB_BIT_ESPERA | CALIB_BIT_SESION_TEMP | CALIB_BIT_SESION_PH)

/* Conectividad (task_conexion): WiFi asociado y con IP. task_mqtt lo espera para arrancar. */
#define CONEXION_BIT_WIFI      (1 << 9)

/* Fallas de hardware: las reportan las tareas con sistema_estado_hw() (task_sistema.h);
 * se activan con SALUD_FALLAS_UMBRAL lecturas fallidas seguidas y se borran con una exitosa. */
#define SALUD_BIT_FALLA_ADC     (1 << 10)
#define SALUD_BIT_FALLA_DS18B20 (1 << 11)
#define SALUD_BIT_FALLA_DISPLAY (1 << 12)
#define SALUD_BIT_ALL           (SALUD_BIT_FALLA_ADC | SALUD_BIT_FALLA_DS18B20 | SALUD_BIT_FALLA_DISPLAY)
#define SALUD_FALLAS_UMBRAL     3

extern QueueHandle_t g_queue_sensor_display;
extern QueueHandle_t g_queue_alim_sistema;
extern QueueHandle_t g_queue_conexion_display;
extern EventGroupHandle_t g_event_group_sistema;

/* Colas de fan-out hacia task_mqtt (no interfieren con los consumidores de
 * display/system: los productores hacen un xQueueOverwrite adicional). */
extern QueueHandle_t g_queue_sensor_mqtt;
extern QueueHandle_t g_queue_alim_mqtt;

/* Fan-out de batería hacia task_display (g_queue_alim_sistema la consume task_sistema). */
extern QueueHandle_t g_queue_alim_display;

/* Estado del sistema (sistema_estado_t) hacia task_display: buzón que escribe task_sistema. */
extern QueueHandle_t g_queue_estado_display;

/* Estado y fallas (msg_sistema_t) hacia task_mqtt: buzón que escribe task_sistema. */
extern QueueHandle_t g_queue_estado_mqtt;

/* Aviso de cambio en los bits de salud (el contenido no importa: el estado está en el event group). */
extern QueueHandle_t g_queue_salud;

#define SISTEMA_QUEUE_SET_LEN (APP_BUZON_LEN   /* g_queue_alim_sistema */  \
                            + APP_BUZON_LEN)  /* g_queue_salud */

/* Conjunto de las colas que consume task_sistema. */
extern QueueSetHandle_t g_set_sistema;

/* Buzón: cola de largo 1 que el productor actualiza con xQueueOverwrite (solo vale el último dato). */
#define APP_BUZON_LEN 1
#define CALIB_QUEUE_LEN 4
#define BINARY_SEM_LEN  1

/* Un queue set debe tener como largo la suma de los largos de sus miembros. */
#define MQTT_QUEUE_SET_LEN (APP_BUZON_LEN   /* g_queue_sensor_mqtt */    \
                          + APP_BUZON_LEN   /* g_queue_alim_mqtt */    \
                          + CALIB_QUEUE_LEN   /* g_queue_calib_ack */           \
                          + APP_BUZON_LEN   /* g_queue_calib_estado_sensor */ \
                          + APP_BUZON_LEN   /* g_queue_calib_estado_bat */    \
                          + APP_BUZON_LEN   /* g_queue_estado_mqtt */   \
                          + BINARY_SEM_LEN)   /* semáforo de conexión de task_mqtt */

extern QueueHandle_t g_queue_calib_sensor;     /* -> task_sensor */
extern QueueHandle_t g_queue_calib_bat;     /* -> task_alim */
extern QueueHandle_t g_queue_calib_ack;
extern QueueHandle_t g_queue_calib_estado_sensor; /* task_sensor -> task_mqtt (largo 1, overwrite) */
extern QueueHandle_t g_queue_calib_estado_bat;    /* task_alim -> task_mqtt (largo 1, overwrite) */

/* Conjunto de las colas que consume task_mqtt (sensores, batería, acks y estado de calibración). */
extern QueueSetHandle_t g_set_mqtt;

#define DISPLAY_QUEUE_SET_LEN (APP_BUZON_LEN   /* g_queue_sensor_display */          \
                             + APP_BUZON_LEN   /* g_queue_alim_display */  \
                             + APP_BUZON_LEN   /* g_queue_conexion_display */        \
                             + APP_BUZON_LEN)  /* g_queue_estado_display */

/* Conjunto de las colas que consume task_display: se crea antes que las tareas porque una
 * cola solo puede agregarse a un set estando vacía. */
extern QueueSetHandle_t g_set_display;

#ifdef __cplusplus
}
#endif

#endif /* APP_IPC_H */
