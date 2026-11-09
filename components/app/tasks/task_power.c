/**
 * @file task_power.c
 * @brief Tarea de administración de la alimentación del equipo.
 *
 * Mide la tensión de la batería (1S Li-ion) reutilizando el canal libre AIN3 del
 * ADS1115, calcula el estado de carga mediante una tabla SoC y publica el estado
 * de la alimentación a power_event_queue.
 *
 * Para obtener una lectura fiable se replica la secuencia del firmware de
 * referencia: se deshabilita el cargador, se espera a que se descarguen las
 * capacidades y se promedian varias muestras en vacío antes de reactivarlo.
 */

#include "task_power.h"
#include "app_shared.h"
#include "drv_ads1115.h"
#include "driver/gpio.h"
#include "esp_log.h"

/*******************************************
 *      PARÁMETROS DE MEDICIÓN
 ******************************************/
#define BAT_ADC_CHANNEL      3                 /* AIN3 del ADS1115 */
#define BAT_ADC_PGA          ADS1115_PGA_4_096V
#define BAT_ADC_VREF         4.096f
#define BAT_DIVIDER_RATIO    2.0f              /* Divisor resistivo R12-R13 (=AJUSTE_BAT) */
#define BAT_CAL_FACTOR       1.0f              /* Ajuste fino de calibración */
#define BAT_NSAMP            5                 /* Muestras a promediar */

/* GPIO segun cableado (conector J3 de la placa CargadorBatLitio1s_SCH_V3). */
#define BAT_GPIO_PLUG        GPIO_NUM_35       /* Entrada: VCC_DET, presencia de alimentación externa (GPIO35 solo-entrada) */
#define BAT_GPIO_CHARGER_EN  GPIO_NUM_25       /* Salida: CHRG_EN, habilita el cargador (CE del TP4056, activo-alto) */
#define BAT_CHARGER_ON       1
#define BAT_CHARGER_OFF      0

/* Tiempos (referencia: apagar cargador y esperar >650ms para medir en vacío) */
#define BAT_SETTLE_MS        650
#define BAT_SAMPLE_GAP_MS    10
#define BAT_PERIOD_PLUG_MS   10000             /* Cadencia con alimentación externa */
#define BAT_PERIOD_NOPLUG_MS 60000             /* Cadencia a batería */

/* Rango de validez (fuera de esto → sin batería / error de lectura) */
#define BAT_V_MAX_VALID      4.35f
#define BAT_V_MIN_VALID      2.50f

static const char *TAG = "TASK_POWER";

/**
 * @brief Punto de la tabla de estado de carga: tensión de reposo → porcentaje.
 */
typedef struct {
    float v;
    uint8_t pct;
} bat_soc_point_t;

/* Tabla SoC típica de una celda Li-ion 1S en reposo (orden descendente). */
static const bat_soc_point_t soc_table[] = {
    {4.20f, 100}, {4.10f, 90}, {4.00f, 80}, {3.92f, 70}, {3.86f, 60},
    {3.82f,  50}, {3.79f, 40}, {3.77f, 30}, {3.74f, 20}, {3.70f, 15},
    {3.62f,  10}, {3.50f,  5}, {3.20f,  0},
};

#define SOC_TABLE_LEN (sizeof(soc_table) / sizeof(soc_table[0]))

/**
 * @brief Convierte una tensión de batería a porcentaje interpolando en la tabla SoC.
 */
static uint8_t bat_percent_from_voltage(float v)
{
    if (v >= soc_table[0].v) {
        return soc_table[0].pct;
    }
    if (v <= soc_table[SOC_TABLE_LEN - 1].v) {
        return soc_table[SOC_TABLE_LEN - 1].pct;
    }

    for (size_t i = 0; i < SOC_TABLE_LEN - 1; i++) {
        if (v <= soc_table[i].v && v > soc_table[i + 1].v) {
            float dv = soc_table[i].v - soc_table[i + 1].v;
            float dp = (float)soc_table[i].pct - (float)soc_table[i + 1].pct;
            float pct = soc_table[i + 1].pct + dp * (v - soc_table[i + 1].v) / dv;
            return (uint8_t)(pct + 0.5f);
        }
    }
    return 0;
}

static void power_init(void)
{
    gpio_config_t plug_cfg = {
        .pin_bit_mask = (1ULL << BAT_GPIO_PLUG),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&plug_cfg);

    gpio_config_t charger_cfg = {
        .pin_bit_mask = (1ULL << BAT_GPIO_CHARGER_EN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&charger_cfg);

    gpio_set_level(BAT_GPIO_CHARGER_EN, BAT_CHARGER_ON);

    /* El ADS1115 lo inicializa task_sensor; llamada defensiva idempotente. */
    drv_ads1115_init();
}

/**
 * @brief Mide la batería en vacío, calcula el estado y publica el evento.
 * @param plug_out Devuelve el estado del plug leído (para ajustar la cadencia).
 */
static void power_measure(bool *plug_out)
{
    bool plug = gpio_get_level(BAT_GPIO_PLUG);
    *plug_out = plug;

    /* Apagar el cargador y esperar a que se descarguen las capacidades. */
    gpio_set_level(BAT_GPIO_CHARGER_EN, BAT_CHARGER_OFF);
    vTaskDelay(pdMS_TO_TICKS(BAT_SETTLE_MS));

    float acum = 0.0f;
    bool ok = true;
    for (int i = 0; i < BAT_NSAMP; i++) {
        int16_t raw = 0;
        float v_ain = 0.0f;
        if (drv_ads1115_read_channel(BAT_ADC_CHANNEL, BAT_ADC_PGA, BAT_ADC_VREF,
                                     &raw, &v_ain) == ESP_OK) {
            acum += v_ain;
        } else {
            ok = false;
        }
        vTaskDelay(pdMS_TO_TICKS(BAT_SAMPLE_GAP_MS));
    }

    /* Restaurar el cargador solo si hay alimentación externa. */
    gpio_set_level(BAT_GPIO_CHARGER_EN, plug ? BAT_CHARGER_ON : BAT_CHARGER_OFF);

    float v_bat = (acum / (float)BAT_NSAMP) * BAT_DIVIDER_RATIO * BAT_CAL_FACTOR;

    power_event_t evt = {0};
    evt.battery_voltage = v_bat;
    evt.valid = ok && (v_bat >= BAT_V_MIN_VALID) && (v_bat <= BAT_V_MAX_VALID);
    evt.battery_percent = evt.valid ? bat_percent_from_voltage(v_bat) : 0;
    evt.charging = plug;

    ESP_LOGI(TAG, "Bateria: %.3f V | %u%% | charging=%d | valid=%d",
             evt.battery_voltage, evt.battery_percent, evt.charging, evt.valid);

    xQueueOverwrite(power_event_queue, &evt);
    if (power_event_mqtt_queue != NULL) {
        xQueueOverwrite(power_event_mqtt_queue, &evt);
    }
}

static void power_run(void)
{
    bool plug = false;
    power_measure(&plug);

    vTaskDelay(pdMS_TO_TICKS(plug ? BAT_PERIOD_PLUG_MS : BAT_PERIOD_NOPLUG_MS));
}

void task_power(void *pvParameters)
{
    power_init();

    while (1) {
        power_run();
    }
}
