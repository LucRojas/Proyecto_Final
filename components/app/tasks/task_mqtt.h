/**
 * @file task_mqtt.h
 * @brief Tarea de publicación de telemetría por MQTT hacia el dashboard.
 */

#ifndef TASK_MQTT_H
#define TASK_MQTT_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea que publica la telemetría del equipo por MQTT.
 *
 * Espera a que el WiFi esté conectado, levanta el cliente esp-mqtt (con Last
 * Will Testament para el tópico de estado) y publica las mediciones de sensores
 * y de batería que recibe por las colas de fan-out `sensor_data_mqtt_queue` y
 * `power_event_mqtt_queue`.
 */
void task_mqtt(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_MQTT_H */
