/**
 * @file task_alim.h
 * @brief Tarea de administración de la alimentación del equipo.
 */

#ifndef TASK_ALIM_H
#define TASK_ALIM_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea encargada de administrar la alimentación del equipo.
 *
 * Supervisa el estado de la batería, procesa la información obtenida y
 * notifica eventos relevantes al sistema.
 */
void task_alim(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_ALIM_H */