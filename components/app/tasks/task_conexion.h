/**
 * @file task_conexion.h
 * @brief Tarea de administración de la conectividad del equipo.
 */

#ifndef TASK_CONEXION_H
#define TASK_CONEXION_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea encargada de administrar la conectividad del equipo.
 *
 * Inicializa los recursos de comunicación, administra las conexiones y
 * notifica eventos al sistema.
 */
void task_conexion(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_CONEXION_H */