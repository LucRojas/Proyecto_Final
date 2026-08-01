#include "task_power.h"
#include "app_shared.h"
#include "esp_log.h"

#define TASK_POWER_PERIOD_MS 1000

static const char *TAG = "TASK_POWER";

typedef enum {
    POWER_STATE_MEDIR = 0,
    POWER_STATE_CONVERTIR,
    POWER_STATE_PUBLICAR,
} power_state_t;

static power_state_t state;
static power_event_t working;
static uint8_t g_battery_pct_sim;

static void power_init(void)
{
    state = POWER_STATE_MEDIR;
    g_battery_pct_sim = 100;
}

static void power_state_medir(void)
{
    vTaskDelay(pdMS_TO_TICKS(TASK_POWER_PERIOD_MS));

    /* TODO: reemplazar por lectura real de hardware de batería (no existe driver hoy). */
    if (g_battery_pct_sim > 0) {
        g_battery_pct_sim--;
    }
    state = POWER_STATE_CONVERTIR;
}

static void power_state_convertir(void)
{
    working.battery_percent = g_battery_pct_sim;
    working.battery_voltage = 3.0f + (g_battery_pct_sim / 100.0f); /* TODO: placeholder */
    working.charging = false;
    working.valid = true;
    state = POWER_STATE_PUBLICAR;
}

static void power_state_publicar(void)
{
    ESP_LOGI(TAG, "Bateria: %u%%", working.battery_percent);
    xQueueOverwrite(power_event_queue, &working);
    state = POWER_STATE_MEDIR;
}

static void power_run(void)
{
    switch (state) {
        case POWER_STATE_MEDIR:
            power_state_medir();
            break;
        case POWER_STATE_CONVERTIR:
            power_state_convertir();
            break;
        case POWER_STATE_PUBLICAR:
            power_state_publicar();
            break;
    }
}

void task_power(void *pvParameters)
{
    power_init();

    while (1) {
        //power_run();
    }
}
