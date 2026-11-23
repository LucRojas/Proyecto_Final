/**
 * @file app_ipc.h
 * @brief Colas, queue sets y event group compartidos entre tareas (los crea app.c).
 *
 * Nombres: g_queue_<dato>_<tarea que la consume>. Las de largo APP_BUZON_LEN son buzones: el
 * productor escribe con xQueueOverwrite y el consumidor siempre lee el último dato.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef APP_IPC_H
#define APP_IPC_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

/* --- Bits de g_event_group_sistema --- */

#define SISTEMA_BIT_ACTIVO   (1 << 0)
#define SISTEMA_BIT_BAT_BAJA (1 << 1)
#define SISTEMA_BIT_ERROR    (1 << 2)
#define SISTEMA_BIT_ALL      (SISTEMA_BIT_ACTIVO | SISTEMA_BIT_BAT_BAJA | SISTEMA_BIT_ERROR)

/* Calibración en curso: cada bit lo pone la tarea dueña y lo consulta la otra antes de
 * empezar un punto, para calibrar un sensor a la vez. */
#define CALIB_BIT_ESPERA      (1 << 5) /* task_sensor: espera de estabilidad */
#define CALIB_BIT_SESION_TEMP (1 << 6) /* task_sensor */
#define CALIB_BIT_SESION_PH   (1 << 7) /* task_sensor */
#define CALIB_BIT_BAT         (1 << 8) /* task_alim */
#define CALIB_BIT_SENSOR_ALL  (CALIB_BIT_ESPERA | CALIB_BIT_SESION_TEMP | CALIB_BIT_SESION_PH)

#define CONEXION_BIT_WIFI (1 << 9) /* WiFi con IP: lo espera task_mqtt para arrancar */

/* Fallas de hardware (sistema_estado_hw): se activan con SALUD_FALLAS_UMBRAL lecturas
 * fallidas seguidas y se borran con la primera buena. */
#define SALUD_BIT_FALLA_ADC     (1 << 10)
#define SALUD_BIT_FALLA_DS18B20 (1 << 11)
#define SALUD_BIT_FALLA_DISPLAY (1 << 12)
#define SALUD_BIT_ALL           (SALUD_BIT_FALLA_ADC | SALUD_BIT_FALLA_DS18B20 | SALUD_BIT_FALLA_DISPLAY)
#define SALUD_FALLAS_UMBRAL     3

/* --- Largos --- */

#define APP_BUZON_LEN   1
#define CALIB_QUEUE_LEN 4
#define BINARY_SEM_LEN  1

/* El largo de un queue set es la suma de los largos de sus miembros:
 *   sistema  2 buzones (alim, salud)
 *   display  4 buzones (sensor, alim, conexion, estado)
 *   mqtt     5 buzones (sensor, alim, calib_estado_sensor, calib_estado_bat, estado), la cola de
 *            acks y el semáforo de conexión al broker */
#define SISTEMA_QUEUE_SET_LEN (2 * APP_BUZON_LEN)
#define DISPLAY_QUEUE_SET_LEN (4 * APP_BUZON_LEN)
#define MQTT_QUEUE_SET_LEN    (5 * APP_BUZON_LEN + CALIB_QUEUE_LEN + BINARY_SEM_LEN)

/* --- task_sistema --- */

extern QueueHandle_t g_queue_alim_sistema; /* msg_alim_t */
extern QueueHandle_t g_queue_salud;        /* solo avisa: el estado está en el event group */
extern QueueSetHandle_t g_set_sistema;

/* --- task_display --- */

extern QueueHandle_t g_queue_sensor_display;   /* msg_sensor_t */
extern QueueHandle_t g_queue_alim_display;     /* msg_alim_t */
extern QueueHandle_t g_queue_conexion_display; /* msg_conexion_t */
extern QueueHandle_t g_queue_estado_display;   /* sistema_estado_t */
extern QueueSetHandle_t g_set_display;

/* --- task_mqtt --- */

extern QueueHandle_t g_queue_sensor_mqtt;         /* msg_sensor_t */
extern QueueHandle_t g_queue_alim_mqtt;           /* msg_alim_t */
extern QueueHandle_t g_queue_calib_ack;           /* calib_ack_t, de task_sensor y task_alim */
extern QueueHandle_t g_queue_calib_estado_sensor; /* calib_estado_sensor_t */
extern QueueHandle_t g_queue_calib_estado_bat;    /* calib_estado_bat_t */
extern QueueHandle_t g_queue_estado_mqtt;         /* msg_sistema_t */
extern QueueSetHandle_t g_set_mqtt;

/* --- Comandos de calibración (los despacha task_mqtt) --- */

extern QueueHandle_t g_queue_calib_sensor; /* calib_comando_t -> task_sensor */
extern QueueHandle_t g_queue_calib_bat;    /* calib_comando_t -> task_alim */

extern EventGroupHandle_t g_event_group_sistema;

#endif /* APP_IPC_H */
