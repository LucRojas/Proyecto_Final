/**
 * @file task_system.h
 * @brief Tarea principal: máquina de estados del sistema (ACTIVO/BAT_BAJA/ERROR).
 */

#ifndef TASK_SYSTEM_H
#define TASK_SYSTEM_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea principal del sistema.
 *
 * Es la encargada de ejecutar la máquina de estados principal del firmware
 * y coordinar el funcionamiento del resto de los módulos.
 */
void task_system(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_SYSTEM_H */