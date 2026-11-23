/**
 * @file task_sistema.h
 * @brief Supervisor: estado del sistema (ACTIVO/BAT_BAJA/ERROR), fallas de hardware y modo
 *        de alimentación.
 */

#ifndef TASK_SISTEMA_H
#define TASK_SISTEMA_H

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tarea supervisora.
 *
 * Deriva el estado de las fallas de hardware (ERROR si el ADS1115 no responde) y de la
 * batería (BAT_BAJA con histéresis), ajusta el bajo consumo según la fuente y publica el
 * estado a task_display y task_mqtt.
 */
void task_sistema(void *pvParameters);

/**
 * @brief Informa el estado de un componente de hardware al supervisor.
 *
 * Actualiza el bit en el event group y, si cambió, despierta al supervisor. Puede llamarse
 * en cada lectura: solo actúa en los cambios.
 *
 * @param bit   SALUD_BIT_FALLA_* (app_ipc.h).
 * @param falla true si el componente está en falla.
 */
void sistema_estado_hw(EventBits_t bit, bool falla);

#ifdef __cplusplus
}
#endif

#endif /* TASK_SISTEMA_H */
