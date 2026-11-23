/**
 * @file task_sistema.h
 * @brief Supervisor: estado del sistema (ACTIVO/BAT_BAJA/ERROR), fallas de hardware y modo de
 *        alimentación.
 *
 * @author Luciano Rojas
 * @date 2026-07
 */

#ifndef TASK_SISTEMA_H
#define TASK_SISTEMA_H

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

void task_sistema(void *pvParameters);

/**
 * @brief Informa al supervisor si un componente está en falla.
 *
 * Se puede llamar en cada lectura: solo actúa (y despierta al supervisor) cuando cambia.
 *
 * @param bit SALUD_BIT_FALLA_* de app_ipc.h.
 */
void sistema_estado_hw(EventBits_t bit, bool falla);

#endif /* TASK_SISTEMA_H */
