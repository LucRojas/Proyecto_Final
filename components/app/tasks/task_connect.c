/**
 * @file task_connect.c
 * @brief Tarea de administración de la conectividad del equipo.
 */

#include "task_connect.h"
#include "app_ipc.h"
#include "msg_connect.h"
#include "srv_wifi.h"
#include "srv_hora.h"
#include "esp_log.h"

#define TASK_CONNECT_PERIOD_MS 1000

#define CONNECT_RSSI_HIST_DB   3

static const char *TAG = "TASK_CONNECT";

typedef enum {
    CONNECT_STATE_INIT = 0,
    CONNECT_STATE_CONECTADO,
    CONNECT_STATE_DESCONECTADO,
    CONNECT_STATE_APROVISIONANDO,
} connect_state_t;

static connect_state_t state;
static uint8_t senal;

static const int8_t connect_rssi_umbral[] = { -72, -60 }; /* dBm para subir a nivel 2 y 3 */
#define CONNECT_RSSI_NUMBRALES (sizeof(connect_rssi_umbral) / sizeof(connect_rssi_umbral[0]))

static void connect_publicar(void)
{
    connect_event_t evt = {
        .conectado = state == CONNECT_STATE_CONECTADO,
        .aprovisionando = state == CONNECT_STATE_APROVISIONANDO,
        .senal = senal,
    };
    xQueueOverwrite(connect_event_queue, &evt);
}

static uint8_t connect_leer_senal(void)
{
    int8_t rssi;

    if (state != CONNECT_STATE_CONECTADO || srv_wifi_rssi(&rssi) != ESP_OK) {
        return 0;
    }

    uint8_t nivel = 1;
    for (uint8_t i = 0; i < CONNECT_RSSI_NUMBRALES; i++) {
        int8_t umbral = connect_rssi_umbral[i];
        if (senal >= i + 2) {
            umbral -= CONNECT_RSSI_HIST_DB; /* para bajar de nivel hay que caer 3 dB por debajo */
        }
        if (rssi >= umbral) {
            nivel = i + 2;
        }
    }
    return nivel;
}

static void connect_init(void)
{
    state = CONNECT_STATE_INIT;
}

static void connect_state_init(void)
{
    if (srv_wifi_iniciar() != ESP_OK) {
        ESP_LOGE(TAG, "WiFi no inicializado: el equipo opera sin conectividad");
    }
    state = CONNECT_STATE_DESCONECTADO;
}

static connect_state_t connect_state_from_drv(srv_wifi_estado_t status)
{
    switch (status) {
        case SRV_WIFI_CONECTADO:
            return CONNECT_STATE_CONECTADO;
        case SRV_WIFI_APROVISIONANDO:
            return CONNECT_STATE_APROVISIONANDO;
        case SRV_WIFI_CONECTANDO:
        case SRV_WIFI_DESCONECTADO:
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

    connect_state_t nuevo_estado = connect_state_from_drv(srv_wifi_estado());
    bool cambio_estado = nuevo_estado != state;
    state = nuevo_estado;

    uint8_t nueva_senal = connect_leer_senal();
    bool cambio_senal = nueva_senal != senal;
    senal = nueva_senal;

    if (cambio_estado) {
        switch (state) {
            case CONNECT_STATE_CONECTADO:
                ESP_LOGI(TAG, "WiFi conectado");
                srv_hora_iniciar();
                break;
            case CONNECT_STATE_APROVISIONANDO:
                ESP_LOGI(TAG, "Modo aprovisionamiento activo (portal cautivo)");
                break;
            case CONNECT_STATE_DESCONECTADO:
                ESP_LOGI(TAG, "WiFi desconectado");
                break;
            default:
                break;
        }
    }
    if (cambio_estado || cambio_senal) {
        connect_publicar();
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
