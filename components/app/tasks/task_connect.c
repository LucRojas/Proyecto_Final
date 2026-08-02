/**
 * @file task_connect.c
 * @brief Tarea de administración de la conectividad del equipo.
 */

#include "task_connect.h"
#include "app_shared.h"
#include "drv_wifi.h"
#include "esp_log.h"

#define TASK_CONNECT_PERIOD_MS 1000

static const char *TAG = "TASK_CONNECT";

typedef enum {
    CONNECT_STATE_INIT = 0,
    CONNECT_STATE_CONECTADO,
    CONNECT_STATE_DESCONECTADO,
    CONNECT_STATE_APROVISIONANDO,
} connect_state_t;

static connect_state_t state;

static void connect_publicar(bool conectado, bool aprovisionando)
{
    connect_event_t evt = {
        .conectado = conectado,
        .aprovisionando = aprovisionando,
    };
    xQueueOverwrite(connect_event_queue, &evt);
}

static void connect_init(void)
{
    state = CONNECT_STATE_INIT;
}

static void connect_state_init(void)
{
    drv_wifi_init();
    state = CONNECT_STATE_DESCONECTADO;
}

static connect_state_t connect_state_from_drv(drv_wifi_status_t status)
{
    switch (status) {
        case DRV_WIFI_STATUS_CONECTADO:
            return CONNECT_STATE_CONECTADO;
        case DRV_WIFI_STATUS_APROVISIONANDO:
            return CONNECT_STATE_APROVISIONANDO;
        case DRV_WIFI_STATUS_CONECTANDO:
        case DRV_WIFI_STATUS_DESCONECTADO:
        default:
            return CONNECT_STATE_DESCONECTADO;
    }
}

static void connect_run(void)
{
    if (state == CONNECT_STATE_INIT) {
        connect_state_init();
        return;
    }

    connect_state_t nuevo_estado = connect_state_from_drv(drv_wifi_get_status());
    if (nuevo_estado == state) {
        return;
    }

    state = nuevo_estado;

    switch (state) {
        case CONNECT_STATE_CONECTADO:
            ESP_LOGI(TAG, "WiFi conectado");
            connect_publicar(true, false);
            break;
        case CONNECT_STATE_APROVISIONANDO:
            ESP_LOGI(TAG, "Modo aprovisionamiento activo (portal cautivo)");
            connect_publicar(false, true);
            break;
        case CONNECT_STATE_DESCONECTADO:
            ESP_LOGI(TAG, "WiFi desconectado");
            connect_publicar(false, false);
            break;
        default:
            break;
    }
}

void task_connect(void *pvParameters)
{
    connect_init();

    while (1) {
        connect_run();

        vTaskDelay(pdMS_TO_TICKS(TASK_CONNECT_PERIOD_MS));
    }
}
