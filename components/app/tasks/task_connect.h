/**
 * @file task_connect.h
 * @brief Tarea de administración de la conectividad del equipo.
 */

#ifndef TASK_CONNECT_H
#define TASK_CONNECT_H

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
void task_connect(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_CONNECT_H */