/**
 * @file task_display.h
 * @brief Tarea de administración del display OLED.
 */

#ifndef TASK_DISPLAY_H
#define TASK_DISPLAY_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea encargada de administrar el display.
 *
 * Inicializa el display, actualiza la información mostrada y responde a los
 * cambios de estado del sistema.
 */
void task_display(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* TASK_DISPLAY_H */