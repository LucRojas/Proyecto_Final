/**
 * @file task_sensor.h
 * @brief Tarea de adquisición y publicación de mediciones de sensores.
 */

#ifndef TASK_SENSOR_H
#define TASK_SENSOR_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea encargada de la adquisición y procesamiento de sensores.
 *
 * Inicializa los sensores, ejecuta la lógica del módulo y publica las
 * mediciones para que otros módulos puedan utilizarlas.
 */
void task_sensor(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_SENSOR_H */