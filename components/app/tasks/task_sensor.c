/**
 * @file task_sensor.c
 * @brief Tarea de adquisición, acondicionamiento y publicación de mediciones de sensores.
 *
 * Por canal analógico: ráfaga de muestras -> media recortada -> pasabajos de primer orden
 * (en tensión) -> conversión a unidad física con compensación por temperatura (sensor_conv).
 * La calibración (sensor_cal) se alimenta con la lectura filtrada de cada ciclo.
 *
 * Mide cada 2 s con cualquier fuente: el consumo lo dominan los periféricos, no la
 * cadencia de medición.
 */

#include "task_sensor.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "hardware.h"
#include "sensor_filter.h"
#include "sensor_conv.h"
#include "sensor_cal.h"
#include "task_system.h"
#include "drv_ads1115.h"
#include "drv_ds18b20.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"

#include <math.h>

#define TASK_SENSOR_PERIOD_MS 2000

#define SENSOR_ADC_PGA  ADS1115_PGA_4_096V
#define SENSOR_ADC_VREF 4.096f

#define SENSOR_NSAMP 10
#define SENSOR_TRIM  2

/* Pasabajos de primer orden: alpha = 1 - exp(-T/tau), con T = TASK_SENSOR_PERIOD_MS */
#define SENSOR_EMA_TAU_PH_S   10.7f
#define SENSOR_EMA_TAU_TDS_S  10.7f
#define SENSOR_EMA_TAU_TURB_S 7.0f

#define SENSOR_DS18B20_RESOLUTION 12

static const char *TAG = "TASK_SENSOR";

typedef enum {
    SENSOR_STATE_IDLE = 0,
    SENSOR_STATE_MEDIR,
    SENSOR_STATE_PROCESAR,
    SENSOR_STATE_PUBLICAR,
} sensor_state_t;

/**
 * @brief Canal analógico: tensión cruda del ciclo y su salida filtrada.
 */
typedef struct {
    uint8_t channel;
    float v_raw;
    bool ok;
    sensor_filter_ema_t ema;
} sensor_channel_t;

static sensor_state_t state;
static sensor_data_t working;
static drv_ds18b20_handle_t ds18b20_handle;
static uint8_t ds18b20_fallas; /* lecturas fallidas seguidas */
static TickType_t last_wake;

static sensor_channel_t ch_ph   = { .channel = HW_ADC_CANAL_PH };
static sensor_channel_t ch_tds  = { .channel = HW_ADC_CANAL_TDS };
static sensor_channel_t ch_turb = { .channel = HW_ADC_CANAL_TURBIDEZ };

/**
 * @brief Tensión en la salida del módulo de turbidez a partir de la del ADC (divisor de la placa).
 */
static float sensor_turb_v_sensor(float v_ain)
{
    return v_ain * HW_DIVISOR_TURBIDEZ;
}

/*******************************************
 *      ADQUISICIÓN
 ******************************************/

static void sensor_acquire_channel(sensor_channel_t *ch)
{
    float samples[SENSOR_NSAMP];

    ch->ok = true;
    for (int i = 0; i < SENSOR_NSAMP; i++) {
        int16_t raw = 0;
        if (drv_ads1115_read_channel(ch->channel, SENSOR_ADC_PGA, SENSOR_ADC_VREF,
                                     &raw, &samples[i]) != ESP_OK) {
            ch->ok = false;
            return;
        }
    }
    ch->v_raw = sensor_filter_trimmed_mean(samples, SENSOR_NSAMP, SENSOR_TRIM);
}

static float sensor_ema_alpha(float tau_s)
{
    return 1.0f - expf(-(TASK_SENSOR_PERIOD_MS / 1000.0f) / tau_s);
}

static void sensor_init(void)
{
    state = SENSOR_STATE_IDLE;

    drv_ds18b20_config_t config = {
        .gpio_pin = HW_GPIO_DS18B20,
        .resolution = SENSOR_DS18B20_RESOLUTION,
    };
    esp_err_t ret = drv_ds18b20_init(&config, &ds18b20_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar DS18B20: %s", esp_err_to_name(ret));
        ds18b20_handle = NULL;
    }

    sensor_cal_iniciar();
    ESP_LOGW(TAG, "pH y TDS en el mismo recipiente interfieren (lazo de masa sin aislacion)");

    ch_ph.ema.alpha = sensor_ema_alpha(SENSOR_EMA_TAU_PH_S);
    ch_tds.ema.alpha = sensor_ema_alpha(SENSOR_EMA_TAU_TDS_S);
    ch_turb.ema.alpha = sensor_ema_alpha(SENSOR_EMA_TAU_TURB_S);
    last_wake = xTaskGetTickCount();

    /* Watchdog: si un ciclo no termina en CONFIG_ESP_TASK_WDT_TIMEOUT_S (p. ej. bus I2C
     * trabado) el equipo se reinicia. */
    if (esp_task_wdt_add(NULL) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo registrar la tarea en el watchdog");
    }
}

static void sensor_state_idle(void)
{
    esp_task_wdt_reset();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_SENSOR_PERIOD_MS));
    state = SENSOR_STATE_MEDIR;
}

static void sensor_state_medir(void)
{
    working.t_us = esp_timer_get_time();
    working.valid_temp = (ds18b20_handle != NULL) &&
        (drv_ds18b20_read_temperature(ds18b20_handle, &working.temp_raw_c) == ESP_OK);
    if (working.valid_temp) {
        const cal_temp_t *cal = sensor_cal_temp();
        working.temperatura_c = sensor_conv_temperatura(working.temp_raw_c, cal->ganancia, cal->offset_c);
    }

    sensor_acquire_channel(&ch_ph);
    sensor_acquire_channel(&ch_tds);
    sensor_acquire_channel(&ch_turb);

    ds18b20_fallas = working.valid_temp ? 0 : (ds18b20_fallas < UINT8_MAX ? ds18b20_fallas + 1 : ds18b20_fallas);
    system_reportar_salud(SALUD_BIT_FALLA_DS18B20, ds18b20_fallas >= SALUD_FALLAS_UMBRAL);
    system_reportar_salud(SALUD_BIT_FALLA_ADC, drv_ads1115_fallas_consecutivas() >= SALUD_FALLAS_UMBRAL);

    state = SENSOR_STATE_PROCESAR;
}

static void sensor_filter_channel(sensor_channel_t *ch)
{
    if (ch->ok) {
        sensor_filter_ema_update(&ch->ema, ch->v_raw);
    } else {
        sensor_filter_ema_reset(&ch->ema);
    }
}

static void sensor_state_procesar(void)
{
    sensor_filter_channel(&ch_ph);
    sensor_filter_channel(&ch_tds);
    sensor_filter_channel(&ch_turb);

    float temp_comp_c = working.valid_temp ? working.temperatura_c : SENSOR_TEMP_REF_C;

    sensor_cal_lectura_t lectura = {
        .temp_ok = working.valid_temp, .temp_raw_c = working.temp_raw_c, .temp_c = working.temperatura_c,
        .ph_ok = ch_ph.ok, .v_ph = ch_ph.ema.y,
        .tds_ok = ch_tds.ok, .v_tds = ch_tds.ema.y,
        .turb_ok = ch_turb.ok, .v_turb = sensor_turb_v_sensor(ch_turb.ema.y),
    };
    sensor_cal_ciclo(&lectura);

    working.valid_ph = ch_ph.ok;
    working.valid_tds = ch_tds.ok;
    working.valid_ntu = ch_turb.ok;
    working.v_ph = ch_ph.ema.y;
    working.v_tds = ch_tds.ema.y;
    working.v_turb = sensor_turb_v_sensor(ch_turb.ema.y);
    working.tds_saturado = ch_tds.ok && (ch_tds.ema.y > TDS_V_SATURACION);
    if (ch_ph.ok) {
        const cal_ph_t *cal = sensor_cal_ph();
        working.ph = sensor_conv_ph(ch_ph.ema.y, temp_comp_c, cal->tension_ph7_v,
                                    cal->pendiente_acida_v_ph, cal->pendiente_basica_v_ph);
    }
    if (ch_tds.ok) {
        working.tds_ppm = sensor_conv_tds(ch_tds.ema.y, temp_comp_c, sensor_cal_tds()->constante_k);
    }
    if (ch_turb.ok) {
        working.turbidez_ntu = sensor_conv_ntu(working.v_turb, sensor_cal_turb()->tension_agua_limpia_v);
    }
    working.valid = working.valid_temp && working.valid_ph && working.valid_tds && working.valid_ntu;

    if (!working.valid) {
        ESP_LOGW(TAG, "Fallo de lectura: temp=%d ph=%d tds=%d ntu=%d",
                 working.valid_temp, working.valid_ph, working.valid_tds, working.valid_ntu);
    }
    state = SENSOR_STATE_PUBLICAR;
}

static void sensor_state_publicar(void)
{
    ESP_LOGI(TAG, "V crudo/filtrado | pH: %.4f/%.4f | TDS: %.4f/%.4f | Turb(AIN): %.4f/%.4f",
             ch_ph.v_raw, ch_ph.ema.y, ch_tds.v_raw, ch_tds.ema.y, ch_turb.v_raw, ch_turb.ema.y);
    ESP_LOGI(TAG, "Temp: %.2f C | pH: %.2f | TDS: %.0f ppm | Turbidez: %.0f NTU",
             working.temperatura_c, working.ph, working.tds_ppm, working.turbidez_ntu);

    xQueueOverwrite(sensor_data_queue, &working);
    if (sensor_data_mqtt_queue != NULL) {
        xQueueOverwrite(sensor_data_mqtt_queue, &working);
    }
    state = SENSOR_STATE_IDLE;
}

static void sensor_run(void)
{
    switch (state) {
        case SENSOR_STATE_IDLE:
            sensor_state_idle();
            break;
        case SENSOR_STATE_MEDIR:
            sensor_state_medir();
            break;
        case SENSOR_STATE_PROCESAR:
            sensor_state_procesar();
            break;
        case SENSOR_STATE_PUBLICAR:
            sensor_state_publicar();
            break;
    }
}

void task_sensor(void *pvParameters)
{
    sensor_init();

    while (1) {
        sensor_run();
    }
}
