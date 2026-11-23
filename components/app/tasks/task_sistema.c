/**
 * @file task_sistema.c
 * @brief Supervisor: máquina de estados del sistema (ACTIVO/BAT_BAJA/ERROR), fallas de
 *        hardware y modo de alimentación (externa / batería con bajo consumo).
 *
 * Se despierta con cada medición de batería (g_queue_alim_sistema) y con cada cambio en los
 * bits de salud (g_queue_salud).
 *   ERROR:    el ADS1115 no responde (sin pH, TDS, turbidez ni batería).
 *   BAT_BAJA: batería <= 20 %, con salida en >= 25 %.
 *   ACTIVO:   el resto. Una falla del DS18B20 o del display no cambia el estado: se informa.
 */

#include "task_sistema.h"
#include "app_ipc.h"
#include "msg_alim.h"
#include "msg_sistema.h"
#include "drv_power.h"
#include "srv_wifi.h"
#include "esp_log.h"

/* Escala lineal (1 % = 10 mV): histéresis de 50 mV, mayor que la variación de la
 * tensión medida por la carga del WiFi y la recuperación de la celda. */
#define SISTEMA_BAT_BAJA_PCT  20 /* entra en BAT_BAJA por debajo de este % (3,20 V) */
#define SISTEMA_BAT_NORMAL_PCT 25 /* vuelve a ACTIVO por encima de este % (3,25 V) */

static const char *TAG = "TASK_SISTEMA";

static sistema_estado_t s_estado = (sistema_estado_t)-1; /* sentinel: fuerza la primera publicación */
static bool s_alim_externa;
static msg_alim_t s_alim;
static bool s_hay_alim;
static EventBits_t s_fallas;
static msg_sistema_t s_publicado;
static bool s_hay_publicado;

static void sistema_cambiar_estado(sistema_estado_t nuevo)
{
    if (nuevo == s_estado) {
        return;
    }

    xEventGroupClearBits(g_event_group_sistema, SISTEMA_BIT_ALL);

    EventBits_t bit = SISTEMA_BIT_ACTIVO;
    if (nuevo == SISTEMA_BAT_BAJA) {
        bit = SISTEMA_BIT_BAT_BAJA;
    } else if (nuevo == SISTEMA_ERROR) {
        bit = SISTEMA_BIT_ERROR;
    }
    xEventGroupSetBits(g_event_group_sistema, bit);

    xQueueOverwrite(g_queue_estado_display, &nuevo);

    s_estado = nuevo;
    ESP_LOGI(TAG, "Transicion de estado -> %d", nuevo);
}

static void sistema_cambiar_alim(bool externa)
{
    static int alim_actual = -1;
    if ((int)externa == alim_actual) {
        return;
    }

    drv_power_set_low_power(!externa);
    srv_wifi_ahorro_energia(!externa);

    alim_actual = externa;
    s_alim_externa = externa;
    ESP_LOGI(TAG, "Alimentacion -> %s", externa ? "EXTERNA" : "BATERIA (bajo consumo)");
}

void sistema_estado_hw(EventBits_t bit, bool falla)
{
    bool activa = (xEventGroupGetBits(g_event_group_sistema) & bit) != 0;
    if (activa == falla) {
        return;
    }
    if (falla) {
        xEventGroupSetBits(g_event_group_sistema, bit);
    } else {
        xEventGroupClearBits(g_event_group_sistema, bit);
    }
    uint8_t aviso = 0;
    xQueueOverwrite(g_queue_salud, &aviso);
}

static void sistema_log_fallas(EventBits_t fallas)
{
    static const struct { EventBits_t bit; const char *nombre; } COMPONENTES[] = {
        { SALUD_BIT_FALLA_ADC,     "ADS1115" },
        { SALUD_BIT_FALLA_DS18B20, "DS18B20" },
        { SALUD_BIT_FALLA_DISPLAY, "display" },
    };
    EventBits_t cambios = fallas ^ s_fallas;
    for (size_t i = 0; i < sizeof(COMPONENTES) / sizeof(COMPONENTES[0]); i++) {
        if (cambios & COMPONENTES[i].bit) {
            if (fallas & COMPONENTES[i].bit) {
                ESP_LOGE(TAG, "Falla de %s", COMPONENTES[i].nombre);
            } else {
                ESP_LOGI(TAG, "%s recuperado", COMPONENTES[i].nombre);
            }
        }
    }
}

/**
 * @brief Estado que corresponde a las fallas y a la última medición de batería.
 *
 * Una lectura de batería inválida sin falla del ADC (error aislado) no cambia el estado.
 */
static sistema_estado_t sistema_evaluar(void)
{
    if (s_fallas & SALUD_BIT_FALLA_ADC) {
        return SISTEMA_ERROR;
    }
    bool bat_baja = (s_estado == SISTEMA_BAT_BAJA);
    if (s_hay_alim && s_alim.valida) {
        if (!s_alim.bat_presente) {
            bat_baja = false;
        } else if (s_alim.porcentaje_bat <= SISTEMA_BAT_BAJA_PCT) {
            bat_baja = true;
        } else if (s_alim.porcentaje_bat >= SISTEMA_BAT_NORMAL_PCT) {
            bat_baja = false;
        }
        /* Zona de histéresis: se mantiene el estado anterior. */
    }
    return bat_baja ? SISTEMA_BAT_BAJA : SISTEMA_ACTIVO;
}

static bool sistema_msg_igual(const msg_sistema_t *a, const msg_sistema_t *b)
{
    return a->estado == b->estado && a->alim_externa == b->alim_externa &&
           a->falla_adc == b->falla_adc && a->falla_ds18b20 == b->falla_ds18b20 &&
           a->falla_display == b->falla_display;
}

/**
 * @brief Publica estado y fallas a task_mqtt, solo si cambiaron.
 */
static void sistema_publicar(void)
{
    msg_sistema_t msg = {
        .estado = s_estado,
        .alim_externa = s_alim_externa,
        .falla_adc = (s_fallas & SALUD_BIT_FALLA_ADC) != 0,
        .falla_ds18b20 = (s_fallas & SALUD_BIT_FALLA_DS18B20) != 0,
        .falla_display = (s_fallas & SALUD_BIT_FALLA_DISPLAY) != 0,
    };
    if (s_hay_publicado && sistema_msg_igual(&msg, &s_publicado)) {
        return;
    }
    s_publicado = msg;
    s_hay_publicado = true;
    xQueueOverwrite(g_queue_estado_mqtt, &msg);
}

static void sistema_iniciar(void)
{
    sistema_cambiar_alim(drv_power_vcc_present());
    sistema_cambiar_estado(SISTEMA_ACTIVO);
    sistema_publicar();
}

static void sistema_ejecutar(void)
{
    QueueSetMemberHandle_t miembro = xQueueSelectFromSet(g_set_sistema, portMAX_DELAY);

    if (miembro == g_queue_alim_sistema) {
        if (xQueueReceive(g_queue_alim_sistema, &s_alim, 0) == pdTRUE) {
            s_hay_alim = true;
            sistema_cambiar_alim(s_alim.alim_externa);
        }
    } else if (miembro == g_queue_salud) {
        uint8_t aviso;
        xQueueReceive(g_queue_salud, &aviso, 0);
    }

    EventBits_t fallas = xEventGroupGetBits(g_event_group_sistema) & SALUD_BIT_ALL;
    sistema_log_fallas(fallas);
    s_fallas = fallas;

    sistema_cambiar_estado(sistema_evaluar());
    sistema_publicar();
}

void task_sistema(void *pvParameters)
{
    sistema_iniciar();

    while (1) {
        sistema_ejecutar();
    }
}
