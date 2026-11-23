/**
 * @file task_system.c
 * @brief Supervisor: máquina de estados del sistema (ACTIVO/BAT_BAJA/ERROR), fallas de
 *        hardware y modo de alimentación (externa / batería con bajo consumo).
 *
 * Se despierta con cada medición de batería (power_event_queue) y con cada cambio en los
 * bits de salud (system_salud_queue).
 *   ERROR:    el ADS1115 no responde (sin pH, TDS, turbidez ni batería).
 *   BAT_BAJA: batería <= 20 %, con salida en >= 25 %.
 *   ACTIVO:   el resto. Una falla del DS18B20 o del display no cambia el estado: se informa.
 */

#include "task_system.h"
#include "app_ipc.h"
#include "msg_power.h"
#include "msg_sistema.h"
#include "drv_power.h"
#include "srv_wifi.h"
#include "esp_log.h"

/* Escala lineal (1 % = 10 mV): histéresis de 50 mV, mayor que la variación de la
 * tensión medida por la carga del WiFi y la recuperación de la celda. */
#define TASK_SYSTEM_BATTERY_LOW_PCT  20 /* entra en BAT_BAJA por debajo de este % (3,20 V) */
#define TASK_SYSTEM_BATTERY_HIGH_PCT 25 /* vuelve a ACTIVO por encima de este % (3,25 V) */

static const char *TAG = "TASK_SYSTEM";

static system_state_t current_state = (system_state_t)-1; /* sentinel: fuerza la primera publicación */
static bool current_alim_externa;
static power_event_t s_power;
static bool s_have_power;
static EventBits_t s_fallas;
static msg_sistema_t s_publicado;
static bool s_hay_publicado;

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

    xQueueOverwrite(system_state_display_queue, &new_state);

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
    srv_wifi_ahorro_energia(!externa);

    current_alim = externa;
    current_alim_externa = externa;
    ESP_LOGI(TAG, "Alimentacion -> %s", externa ? "EXTERNA" : "BATERIA (bajo consumo)");
}

void system_reportar_salud(EventBits_t bit, bool falla)
{
    bool activa = (xEventGroupGetBits(system_state_event_group) & bit) != 0;
    if (activa == falla) {
        return;
    }
    if (falla) {
        xEventGroupSetBits(system_state_event_group, bit);
    } else {
        xEventGroupClearBits(system_state_event_group, bit);
    }
    uint8_t aviso = 0;
    xQueueOverwrite(system_salud_queue, &aviso);
}

static void system_log_fallas(EventBits_t fallas)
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
static system_state_t system_evaluar(void)
{
    if (s_fallas & SALUD_BIT_FALLA_ADC) {
        return SYSTEM_STATE_ERROR;
    }
    bool bat_baja = (current_state == SYSTEM_STATE_BAT_BAJA);
    if (s_have_power && s_power.valid) {
        if (!s_power.present) {
            bat_baja = false;
        } else if (s_power.battery_percent <= TASK_SYSTEM_BATTERY_LOW_PCT) {
            bat_baja = true;
        } else if (s_power.battery_percent >= TASK_SYSTEM_BATTERY_HIGH_PCT) {
            bat_baja = false;
        }
        /* Zona de histéresis: se mantiene el estado anterior. */
    }
    return bat_baja ? SYSTEM_STATE_BAT_BAJA : SYSTEM_STATE_ACTIVO;
}

static bool system_msg_igual(const msg_sistema_t *a, const msg_sistema_t *b)
{
    return a->estado == b->estado && a->alimentacion_externa == b->alimentacion_externa &&
           a->falla_adc == b->falla_adc && a->falla_ds18b20 == b->falla_ds18b20 &&
           a->falla_display == b->falla_display;
}

/**
 * @brief Publica estado y fallas a task_mqtt, solo si cambiaron.
 */
static void system_publicar(void)
{
    msg_sistema_t msg = {
        .estado = current_state,
        .alimentacion_externa = current_alim_externa,
        .falla_adc = (s_fallas & SALUD_BIT_FALLA_ADC) != 0,
        .falla_ds18b20 = (s_fallas & SALUD_BIT_FALLA_DS18B20) != 0,
        .falla_display = (s_fallas & SALUD_BIT_FALLA_DISPLAY) != 0,
    };
    if (s_hay_publicado && system_msg_igual(&msg, &s_publicado)) {
        return;
    }
    s_publicado = msg;
    s_hay_publicado = true;
    xQueueOverwrite(system_state_mqtt_queue, &msg);
}

static void system_init(void)
{
    system_set_alim(drv_power_vcc_present());
    system_set_state(SYSTEM_STATE_ACTIVO);
    system_publicar();
}

static void system_run(void)
{
    QueueSetMemberHandle_t miembro = xQueueSelectFromSet(system_queue_set, portMAX_DELAY);

    if (miembro == power_event_queue) {
        if (xQueueReceive(power_event_queue, &s_power, 0) == pdTRUE) {
            s_have_power = true;
            system_set_alim(s_power.charging);
        }
    } else if (miembro == system_salud_queue) {
        uint8_t aviso;
        xQueueReceive(system_salud_queue, &aviso, 0);
    }

    EventBits_t fallas = xEventGroupGetBits(system_state_event_group) & SALUD_BIT_ALL;
    system_log_fallas(fallas);
    s_fallas = fallas;

    system_set_state(system_evaluar());
    system_publicar();
}

void task_system(void *pvParameters)
{
    system_init();

    while (1) {
        system_run();
    }
}
