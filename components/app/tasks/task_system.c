/**
 * @file task_system.c
 * @brief Tarea principal: máquina de estados del sistema (ACTIVO/REPOSO/ERROR).
 */

#include "task_system.h"
#include "app_shared.h"
#include "esp_log.h"

#define TASK_SYSTEM_TICK_MS          200
#define TASK_SYSTEM_BATTERY_LOW_PCT  18 /* entra en REPOSO por debajo de este % */
#define TASK_SYSTEM_BATTERY_HIGH_PCT 22 /* vuelve a ACTIVO por encima de este % */

static const char *TAG = "TASK_SYSTEM";

static system_state_t current_state = (system_state_t)-1; /* sentinel: fuerza la primera publicación */

static void system_set_state(system_state_t new_state)
{
    if (new_state == current_state) {
        return;
    }

    xEventGroupClearBits(system_state_event_group, SYSTEM_STATE_BIT_ALL);

    EventBits_t bit = SYSTEM_STATE_BIT_ACTIVO;
    if (new_state == SYSTEM_STATE_REPOSO) {
        bit = SYSTEM_STATE_BIT_REPOSO;
    } else if (new_state == SYSTEM_STATE_ERROR) {
        bit = SYSTEM_STATE_BIT_ERROR;
    }
    xEventGroupSetBits(system_state_event_group, bit);

    current_state = new_state;
    ESP_LOGI(TAG, "Transicion de estado -> %d", new_state);
}

static void system_init(void)
{
    system_set_state(SYSTEM_STATE_ACTIVO);
}

static void system_run(void)
{
    power_event_t evt;
    if (xQueueReceive(power_event_queue, &evt, pdMS_TO_TICKS(TASK_SYSTEM_TICK_MS)) != pdTRUE) {
        return;
    }

    if (!evt.valid) {
        system_set_state(SYSTEM_STATE_ERROR);
    } else if (!evt.present) {
        system_set_state(SYSTEM_STATE_ACTIVO);
    } else if (evt.battery_percent <= TASK_SYSTEM_BATTERY_LOW_PCT) {
        system_set_state(SYSTEM_STATE_REPOSO);
    } else if (evt.battery_percent >= TASK_SYSTEM_BATTERY_HIGH_PCT) {
        system_set_state(SYSTEM_STATE_ACTIVO);
    } else {
        /* Zona de histéresis: mantener REPOSO si venía de ahí; si no, ACTIVO
           (también recupera desde ERROR con una lectura válida). */
        if (current_state != SYSTEM_STATE_REPOSO) {
            system_set_state(SYSTEM_STATE_ACTIVO);
        }
    }
}

void task_system(void *pvParameters)
{
    system_init();

    while (1) {
        system_run();
    }
}
