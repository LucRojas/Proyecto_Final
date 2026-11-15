/**
 * @file task_system.c
 * @brief Tarea principal: máquina de estados del sistema (ACTIVO/BAT_BAJA/ERROR) y
 *        modo de alimentación (externa / batería con bajo consumo).
 */

#include "task_system.h"
#include "app_shared.h"
#include "drv_power.h"
#include "drv_wifi.h"
#include "esp_log.h"

/* Escala lineal (1 % = 10 mV): histéresis de 50 mV, mayor que la variación de la
 * tensión medida por la carga del WiFi y la recuperación de la celda. */
#define TASK_SYSTEM_BATTERY_LOW_PCT  20 /* entra en BAT_BAJA por debajo de este % (3,20 V) */
#define TASK_SYSTEM_BATTERY_HIGH_PCT 25 /* vuelve a ACTIVO por encima de este % (3,25 V) */

static const char *TAG = "TASK_SYSTEM";

static system_state_t current_state = (system_state_t)-1; /* sentinel: fuerza la primera publicación */

static void system_set_state(system_state_t new_state)
{
    if (new_state == current_state) {
        return;
    }

    xEventGroupClearBits(system_state_event_group, SYSTEM_STATE_BIT_ALL);

    EventBits_t bit = SYSTEM_STATE_BIT_ACTIVO;
    if (new_state == SYSTEM_STATE_BAT_BAJA) {
        bit = SYSTEM_STATE_BIT_BAT_BAJA;
    } else if (new_state == SYSTEM_STATE_ERROR) {
        bit = SYSTEM_STATE_BIT_ERROR;
    }
    xEventGroupSetBits(system_state_event_group, bit);

    current_state = new_state;
    ESP_LOGI(TAG, "Transicion de estado -> %d", new_state);
}

static void system_set_alim(bool externa)
{
    static int current_alim = -1;
    if ((int)externa == current_alim) {
        return;
    }

    drv_power_set_low_power(!externa);
    drv_wifi_set_power_save(!externa);
    xEventGroupClearBits(system_state_event_group, SYSTEM_ALIM_BIT_ALL);
    xEventGroupSetBits(system_state_event_group,
                       externa ? SYSTEM_ALIM_BIT_EXTERNA : SYSTEM_ALIM_BIT_BATERIA);

    current_alim = externa;
    ESP_LOGI(TAG, "Alimentacion -> %s", externa ? "EXTERNA" : "BATERIA (bajo consumo)");
}

static void system_init(void)
{
    system_set_alim(drv_power_vcc_present());
    system_set_state(SYSTEM_STATE_ACTIVO);
}

static void system_run(void)
{
    power_event_t evt;
    xQueueReceive(power_event_queue, &evt, portMAX_DELAY);

    system_set_alim(evt.charging);

    if (!evt.valid) {
        system_set_state(SYSTEM_STATE_ERROR);
    } else if (!evt.present) {
        system_set_state(SYSTEM_STATE_ACTIVO);
    } else if (evt.battery_percent <= TASK_SYSTEM_BATTERY_LOW_PCT) {
        system_set_state(SYSTEM_STATE_BAT_BAJA);
    } else if (evt.battery_percent >= TASK_SYSTEM_BATTERY_HIGH_PCT) {
        system_set_state(SYSTEM_STATE_ACTIVO);
    } else {
        /* Zona de histéresis: mantener BAT_BAJA si venía de ahí; si no, ACTIVO
           (también recupera desde ERROR con una lectura válida). */
        if (current_state != SYSTEM_STATE_BAT_BAJA) {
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
