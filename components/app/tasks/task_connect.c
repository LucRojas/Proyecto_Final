/**
 * @file task_connect.c
 * @brief Tarea de administración de la conectividad del equipo.
 */

#include "task_connect.h"
#include "esp_log.h"

#define TASK_CONNECT_PERIOD_MS 1000

static const char *TAG = "TASK_CONNECT";

typedef enum {
    CONNECT_STATE_INIT = 0,
    CONNECT_STATE_CONECTADO,
    CONNECT_STATE_DESCONECTADO,
} connect_state_t;

static connect_state_t state;

static void connect_init(void)
{
    state = CONNECT_STATE_INIT;
}

static void connect_state_init(void)
{
    /* TODO: no existe driver WiFi/BLE. Cuando exista, inicializar acá y decidir
     * el próximo estado según el resultado. */
    ESP_LOGI(TAG, "Sin stack de conectividad disponible todavia");
    state = CONNECT_STATE_DESCONECTADO;
}

static void connect_state_conectado(void)
{
    /* TODO: lógica real de conexión activa. */
}

static void connect_state_desconectado(void)
{
    /* TODO: intento de reconexión real. */
}

static void connect_run(void)
{
    switch (state) {
        case CONNECT_STATE_INIT:
            connect_state_init();
            break;
        case CONNECT_STATE_CONECTADO:
            connect_state_conectado();
            break;
        case CONNECT_STATE_DESCONECTADO:
            connect_state_desconectado();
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
