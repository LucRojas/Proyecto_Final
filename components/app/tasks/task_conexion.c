/**
 * @file task_conexion.c
 * @brief Tarea de administración de la conectividad del equipo.
 *
 * Se despierta por notificación cuando srv_wifi cambia de estado; mientras hay conexión,
 * además, cada CONEXION_RSSI_PERIODO_MS para actualizar el nivel de señal. Publica el estado
 * a task_display y el bit CONEXION_BIT_WIFI (lo espera task_mqtt).
 */

#include "task_conexion.h"
#include "app_ipc.h"
#include "msg_conexion.h"
#include "srv_wifi.h"
#include "srv_hora.h"
#include "esp_log.h"

#define CONEXION_RSSI_PERIODO_MS 5000

#define CONEXION_RSSI_HIST_DB   3

static const char *TAG = "TASK_CONEXION";

typedef enum {
    CONEXION_INICIO = 0,
    CONEXION_CONECTADO,
    CONEXION_DESCONECTADO,
    CONEXION_APROVISIONANDO,
} conexion_estado_t;

static conexion_estado_t s_estado;
static uint8_t s_senal;
static TaskHandle_t s_tarea;

static const int8_t CONEXION_RSSI_UMBRAL[] = { -72, -60 }; /* dBm para subir a nivel 2 y 3 */
#define CONEXION_RSSI_NUMBRALES (sizeof(CONEXION_RSSI_UMBRAL) / sizeof(CONEXION_RSSI_UMBRAL[0]))

static void conexion_publicar(void)
{
    msg_conexion_t evt = {
        .conectado = s_estado == CONEXION_CONECTADO,
        .aprovisionando = s_estado == CONEXION_APROVISIONANDO,
        .senal = s_senal,
    };
    xQueueOverwrite(g_queue_conexion_display, &evt);
}

static uint8_t conexion_leer_senal(void)
{
    int8_t rssi;

    if (s_estado != CONEXION_CONECTADO || srv_wifi_rssi(&rssi) != ESP_OK) {
        return 0;
    }

    uint8_t nivel = 1;
    for (uint8_t i = 0; i < CONEXION_RSSI_NUMBRALES; i++) {
        int8_t umbral = CONEXION_RSSI_UMBRAL[i];
        if (s_senal >= i + 2) {
            umbral -= CONEXION_RSSI_HIST_DB; /* para bajar de nivel hay que caer 3 dB por debajo */
        }
        if (rssi >= umbral) {
            nivel = i + 2;
        }
    }
    return nivel;
}

/**
 * @brief Callback de srv_wifi (contexto del event loop): solo despierta a la tarea.
 */
static void conexion_wifi_cambio(srv_wifi_estado_t estado)
{
    (void)estado;
    xTaskNotifyGive(s_tarea);
}

static void conexion_iniciar(void)
{
    s_estado = CONEXION_INICIO;
    s_tarea = xTaskGetCurrentTaskHandle();
}

static void conexion_estado_inicio(void)
{
    if (srv_wifi_iniciar(conexion_wifi_cambio) != ESP_OK) {
        ESP_LOGE(TAG, "WiFi no inicializado: el equipo opera sin conectividad");
    }
    s_estado = CONEXION_DESCONECTADO;
}

static conexion_estado_t conexion_estado_desde_wifi(srv_wifi_estado_t estado_wifi)
{
    switch (estado_wifi) {
        case SRV_WIFI_CONECTADO:
            return CONEXION_CONECTADO;
        case SRV_WIFI_APROVISIONANDO:
            return CONEXION_APROVISIONANDO;
        case SRV_WIFI_CONECTANDO:
        case SRV_WIFI_DESCONECTADO:
        default:
            return CONEXION_DESCONECTADO;
    }
}

static void conexion_ejecutar(void)
{
    if (s_estado == CONEXION_INICIO) {
        conexion_estado_inicio();
        return;
    }

    conexion_estado_t nuevo_estado = conexion_estado_desde_wifi(srv_wifi_estado());
    bool cambio_estado = nuevo_estado != s_estado;
    s_estado = nuevo_estado;

    uint8_t nueva_senal = conexion_leer_senal();
    bool cambio_senal = nueva_senal != s_senal;
    s_senal = nueva_senal;

    if (cambio_estado) {
        switch (s_estado) {
            case CONEXION_CONECTADO:
                ESP_LOGI(TAG, "WiFi conectado");
                srv_hora_iniciar();
                xEventGroupSetBits(g_event_group_sistema, CONEXION_BIT_WIFI);
                break;
            case CONEXION_APROVISIONANDO:
                ESP_LOGI(TAG, "Modo aprovisionamiento activo (portal cautivo)");
                xEventGroupClearBits(g_event_group_sistema, CONEXION_BIT_WIFI);
                break;
            case CONEXION_DESCONECTADO:
                ESP_LOGI(TAG, "WiFi desconectado");
                xEventGroupClearBits(g_event_group_sistema, CONEXION_BIT_WIFI);
                break;
            default:
                break;
        }
    }
    if (cambio_estado || cambio_senal) {
        conexion_publicar();
    }
}

void task_conexion(void *pvParameters)
{
    conexion_iniciar();

    while (1) {
        conexion_ejecutar();

        /* Sin conexión no hay señal que actualizar: solo se espera el próximo cambio de estado. */
        TickType_t espera = (s_estado == CONEXION_CONECTADO) ? pdMS_TO_TICKS(CONEXION_RSSI_PERIODO_MS)
                                                               : portMAX_DELAY;
        ulTaskNotifyTake(pdTRUE, espera);
    }
}
