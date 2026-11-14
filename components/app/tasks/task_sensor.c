/**
 * @file task_sensor.c
 * @brief Tarea de adquisición, acondicionamiento y publicación de mediciones de sensores.
 *
 * Por canal analógico: ráfaga de muestras -> media recortada -> EMA (en tensión)
 * -> conversión a unidad física con compensación por temperatura.
 * Los parámetros de calibración se guardan en NVS (namespace "sensor_cal").
 *
 * Con alimentación externa mide cada 2 s y a batería cada 10 s. El EMA se define por
 * su constante de tiempo: alpha = 1 - exp(-T/tau) se recalcula con el período T de
 * cada modo, de modo que el filtrado en segundos es el mismo en ambos.
 */

#include "task_sensor.h"
#include "app_shared.h"
#include "sensor_filter.h"
#include "drv_ads1115.h"
#include "drv_ds18b20.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <math.h>

#define TASK_SENSOR_PERIOD_MS     2000
#define TASK_SENSOR_PERIOD_BAT_MS 10000

#define SENSOR_CHANNEL_TDS      0
#define SENSOR_CHANNEL_PH       1
#define SENSOR_CHANNEL_TURBIDEZ 2

#define SENSOR_ADC_PGA  ADS1115_PGA_4_096V
#define SENSOR_ADC_VREF 4.096f

#define SENSOR_NSAMP 10
#define SENSOR_TRIM  2

/* alpha = T / (tau + T), con T = 2 s */
/* Constantes de tiempo del EMA (con T = 2 s equivalen a alpha = 0,17 / 0,17 / 0,25) */
#define SENSOR_EMA_TAU_PH_S   10.7f
#define SENSOR_EMA_TAU_TDS_S  10.7f
#define SENSOR_EMA_TAU_TURB_S 7.0f

#define SENSOR_DS18B20_GPIO       GPIO_NUM_4
#define SENSOR_DS18B20_RESOLUTION 12
#define SENSOR_TEMP_REF_C         25.0f
#define KELVIN_OFFSET             273.15f

/* pH (PH-4502C, offset ajustado a 2,0 V en pH 7). Valores por defecto sin calibrar. */
#define PH_DEFAULT_V7       2.00f
#define PH_DEFAULT_SLOPE    (-0.18f) /* V/pH */
#define PH_MIN_SEPARATION_V 0.20f
#define PH_MIN              0.0f
#define PH_MAX              14.0f

/* TDS (DFRobot SEN0244, librería GravityTDS) */
#define TDS_DEFAULT_K     1.0f
#define TDS_K_MIN         0.25f
#define TDS_K_MAX         4.0f
#define TDS_TEMP_COEF     0.02f /* 2 %/°C */
#define TDS_FACTOR        0.5f
#define TDS_POLY_A3       133.42f
#define TDS_POLY_A2       (-255.86f)
#define TDS_POLY_A1       857.39f

/* Turbidez (DFRobot SEN0189 a 5 V, divisor 1/2 hacia el ADC) */
#define TURB_DIVIDER_RATIO    2.0f
#define TURB_V_CLEAR_NOMINAL  4.2f
#define TURB_V_CLEAR_MIN      3.5f
#define TURB_V_CLEAR_MAX      4.5f
#define TURB_V_CURVE_MIN      2.5f
#define TURB_NTU_MAX          3000.0f
#define TURB_POLY_A2          (-1120.4f)
#define TURB_POLY_A1          5742.3f
#define TURB_POLY_A0          (-4352.9f)

#define CAL_NVS_NAMESPACE "sensor_cal"
#define CAL_NVS_KEY       "cal"

#define CAL_FLAG_PH4  (1 << 0)
#define CAL_FLAG_PH7  (1 << 1)
#define CAL_FLAG_PH10 (1 << 2)
#define CAL_FLAG_TDS  (1 << 3)
#define CAL_FLAG_TURB (1 << 4)
#define CAL_FLAG_PH_ALL (CAL_FLAG_PH4 | CAL_FLAG_PH7 | CAL_FLAG_PH10)

static const char *TAG = "TASK_SENSOR";

typedef enum {
    SENSOR_STATE_IDLE = 0,
    SENSOR_STATE_MEDIR,
    SENSOR_STATE_PROCESAR,
    SENSOR_STATE_PUBLICAR,
} sensor_state_t;

/**
 * @brief Parámetros de calibración persistidos en NVS.
 */
typedef struct {
    float ph_v4;
    float ph_v7;
    float ph_v10;
    float ph_p4;  /* pH real del buffer usado en cada punto */
    float ph_p7;
    float ph_p10;
    float ph_t_cal;
    float tds_k;
    float turb_v_clear;
    uint32_t flags;
} sensor_cal_t;

/**
 * @brief Canal analógico: tensión cruda del ciclo y su EMA.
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
static TickType_t last_wake;
static bool low_power;

static void sensor_set_mode(bool bat);
static sensor_cal_t cal;
static float temp_comp_c;

static sensor_channel_t ch_ph   = { .channel = SENSOR_CHANNEL_PH };
static sensor_channel_t ch_tds  = { .channel = SENSOR_CHANNEL_TDS };
static sensor_channel_t ch_turb = { .channel = SENSOR_CHANNEL_TURBIDEZ };

/*******************************************
 *      CALIBRACIÓN (NVS)
 ******************************************/

/**
 * @brief Los puntos de pH no calibrados se derivan de V7 con la pendiente nominal.
 */
static void cal_fill_ph(void)
{
    if (!(cal.flags & CAL_FLAG_PH7)) {
        cal.ph_p7 = 7.0f;
        cal.ph_v7 = PH_DEFAULT_V7;
    }
    if (!(cal.flags & CAL_FLAG_PH4)) {
        cal.ph_p4 = 4.0f;
        cal.ph_v4 = cal.ph_v7 + PH_DEFAULT_SLOPE * (cal.ph_p4 - cal.ph_p7);
    }
    if (!(cal.flags & CAL_FLAG_PH10)) {
        cal.ph_p10 = 10.0f;
        cal.ph_v10 = cal.ph_v7 + PH_DEFAULT_SLOPE * (cal.ph_p10 - cal.ph_p7);
    }
}

static void cal_set_defaults_ph(void)
{
    cal.flags &= ~CAL_FLAG_PH_ALL;
    cal.ph_t_cal = SENSOR_TEMP_REF_C;
    cal_fill_ph();
}

static void cal_set_defaults_tds(void)
{
    cal.tds_k = TDS_DEFAULT_K;
    cal.flags &= ~CAL_FLAG_TDS;
}

static void cal_set_defaults_turb(void)
{
    cal.turb_v_clear = TURB_V_CLEAR_NOMINAL;
    cal.flags &= ~CAL_FLAG_TURB;
}

static void cal_load(void)
{
    cal.flags = 0;
    cal_set_defaults_ph();
    cal_set_defaults_tds();
    cal_set_defaults_turb();

    nvs_handle_t h;
    if (nvs_open(CAL_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        sensor_cal_t stored;
        size_t len = sizeof(stored);
        if (nvs_get_blob(h, CAL_NVS_KEY, &stored, &len) == ESP_OK && len == sizeof(stored)) {
            cal = stored;
        }
        nvs_close(h);
    }
    cal_fill_ph();

    if ((cal.flags & CAL_FLAG_PH_ALL) != CAL_FLAG_PH_ALL) {
        ESP_LOGW(TAG, "pH sin calibrar completo (flags=0x%02lx), se usan valores nominales en los puntos faltantes",
                 (unsigned long)cal.flags);
    }
    if (!(cal.flags & CAL_FLAG_TDS)) {
        ESP_LOGW(TAG, "TDS sin calibrar, K=%.2f", cal.tds_k);
    }
    if (!(cal.flags & CAL_FLAG_TURB)) {
        ESP_LOGW(TAG, "Turbidez sin calibrar, V_limpia=%.2f V", cal.turb_v_clear);
    }
}

static esp_err_t cal_save(void)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_set_blob(h, CAL_NVS_KEY, &cal, sizeof(cal));
    if (ret == ESP_OK) {
        ret = nvs_commit(h);
    }
    nvs_close(h);
    return ret;
}

/*******************************************
 *      CONVERSIONES
 ******************************************/

static float sensor_turb_v_sensor(float v_ain)
{
    return v_ain * TURB_DIVIDER_RATIO;
}

static float sensor_tds_poly(float v)
{
    return (TDS_POLY_A3 * v * v * v) + (TDS_POLY_A2 * v * v) + (TDS_POLY_A1 * v);
}

/**
 * @brief pH por tramos (ácido: V4-V7, básico: V7-V10) con pendiente de Nernst corregida por temperatura.
 */
static float sensor_ph_from_voltage(float v, float temp_c)
{
    float slope_acid = (cal.ph_v4 - cal.ph_v7) / (cal.ph_p4 - cal.ph_p7);
    float slope_base = (cal.ph_v10 - cal.ph_v7) / (cal.ph_p10 - cal.ph_p7);
    float slope = (v >= cal.ph_v7) ? slope_acid : slope_base;

    slope *= (temp_c + KELVIN_OFFSET) / (cal.ph_t_cal + KELVIN_OFFSET);

    float ph = cal.ph_p7 + (v - cal.ph_v7) / slope;
    if (ph < PH_MIN) ph = PH_MIN;
    if (ph > PH_MAX) ph = PH_MAX;
    return ph;
}

static float sensor_tds_from_voltage(float v, float temp_c)
{
    float ec = sensor_tds_poly(v) * cal.tds_k;
    float ec25 = ec / (1.0f + TDS_TEMP_COEF * (temp_c - SENSOR_TEMP_REF_C));
    float tds = ec25 * TDS_FACTOR;
    return (tds < 0.0f) ? 0.0f : tds;
}

static float sensor_ntu_from_voltage(float v_ain)
{
    float v = sensor_turb_v_sensor(v_ain) + (TURB_V_CLEAR_NOMINAL - cal.turb_v_clear);

    if (v >= TURB_V_CLEAR_NOMINAL) {
        return 0.0f;
    }
    if (v <= TURB_V_CURVE_MIN) {
        return TURB_NTU_MAX;
    }
    float ntu = (TURB_POLY_A2 * v * v) + (TURB_POLY_A1 * v) + TURB_POLY_A0;
    if (ntu < 0.0f) ntu = 0.0f;
    if (ntu > TURB_NTU_MAX) ntu = TURB_NTU_MAX;
    return ntu;
}

/*******************************************
 *      COMANDOS DE CALIBRACIÓN
 ******************************************/

static bool cal_ph_order_ok(void)
{
    return ((cal.ph_v4 - cal.ph_v7) >= PH_MIN_SEPARATION_V) &&
           ((cal.ph_v7 - cal.ph_v10) >= PH_MIN_SEPARATION_V);
}

static calib_err_t cal_point_ph(float point, float ph_real, float *value)
{
    if (!ch_ph.ok || !ch_ph.ema.init) {
        return CALIB_ERR_LECTURA;
    }

    sensor_cal_t prev = cal;
    float v = ch_ph.ema.y;
    *value = v;

    if (point == 4.0f) {
        cal.ph_v4 = v;
        cal.ph_p4 = ph_real;
        cal.flags |= CAL_FLAG_PH4;
    } else if (point == 7.0f) {
        cal.ph_v7 = v;
        cal.ph_p7 = ph_real;
        cal.flags |= CAL_FLAG_PH7;
    } else if (point == 10.0f) {
        cal.ph_v10 = v;
        cal.ph_p10 = ph_real;
        cal.flags |= CAL_FLAG_PH10;
    } else {
        return CALIB_ERR_RANGO;
    }
    cal.ph_t_cal = working.valid_temp ? working.temperatura_c : SENSOR_TEMP_REF_C;
    cal_fill_ph();

    if (!cal_ph_order_ok()) {
        ESP_LOGW(TAG, "Calibracion pH %.0f rechazada: V4 > V7 > V10 con separacion >= %.2f V no se cumple",
                 point, PH_MIN_SEPARATION_V);
        cal = prev;
        return CALIB_ERR_RANGO;
    }
    return CALIB_ERR_NONE;
}

static calib_err_t cal_point_tds(float ec_ref, float *value)
{
    if (!ch_tds.ok || !ch_tds.ema.init) {
        return CALIB_ERR_LECTURA;
    }

    float poly = sensor_tds_poly(ch_tds.ema.y);
    if (poly <= 0.0f) {
        return CALIB_ERR_RANGO;
    }
    float ec_at_temp = ec_ref * (1.0f + TDS_TEMP_COEF * (temp_comp_c - SENSOR_TEMP_REF_C));
    float k = ec_at_temp / poly;
    *value = k;

    if (k < TDS_K_MIN || k > TDS_K_MAX) {
        ESP_LOGW(TAG, "Calibracion TDS rechazada: K=%.3f fuera de [%.2f, %.2f]", k, TDS_K_MIN, TDS_K_MAX);
        return CALIB_ERR_RANGO;
    }
    cal.tds_k = k;
    cal.flags |= CAL_FLAG_TDS;
    return CALIB_ERR_NONE;
}

static calib_err_t cal_point_turb(float *value)
{
    if (!ch_turb.ok || !ch_turb.ema.init) {
        return CALIB_ERR_LECTURA;
    }

    float v_clear = sensor_turb_v_sensor(ch_turb.ema.y);
    *value = v_clear;

    if (v_clear < TURB_V_CLEAR_MIN || v_clear > TURB_V_CLEAR_MAX) {
        ESP_LOGW(TAG, "Calibracion turbidez rechazada: V_limpia=%.3f V fuera de [%.1f, %.1f]",
                 v_clear, TURB_V_CLEAR_MIN, TURB_V_CLEAR_MAX);
        return CALIB_ERR_RANGO;
    }
    cal.turb_v_clear = v_clear;
    cal.flags |= CAL_FLAG_TURB;
    return CALIB_ERR_NONE;
}

static void sensor_send_ack(const calib_cmd_t *cmd, calib_err_t err, float value)
{
    calib_ack_t ack = { .cmd = *cmd, .value = value, .ok = (err == CALIB_ERR_NONE), .err = err };

    ESP_LOGI(TAG, "Calibracion sensor=%d accion=%d punto=%.2f ref=%.2f -> err=%d valor=%.4f",
             cmd->sensor, cmd->action, cmd->point, cmd->ref, err, value);
    xQueueSend(calib_ack_queue, &ack, 0);
}

static void sensor_process_calib(const calib_cmd_t *cmd)
{
    calib_err_t err = CALIB_ERR_NONE;
    float value = 0.0f;

    if (cmd->action == CALIB_ACTION_RESET) {
        switch (cmd->sensor) {
            case CALIB_SENSOR_PH:   cal_set_defaults_ph();   break;
            case CALIB_SENSOR_TDS:  cal_set_defaults_tds();  break;
            case CALIB_SENSOR_TURB: cal_set_defaults_turb(); break;
            default:                err = CALIB_ERR_RANGO;   break;
        }
    } else {
        switch (cmd->sensor) {
            case CALIB_SENSOR_PH:   err = cal_point_ph(cmd->point, cmd->ref, &value); break;
            case CALIB_SENSOR_TDS:  err = cal_point_tds(cmd->ref, &value);            break;
            case CALIB_SENSOR_TURB: err = cal_point_turb(&value);                     break;
            default:                err = CALIB_ERR_RANGO;                            break;
        }
    }

    if (err == CALIB_ERR_NONE) {
        esp_err_t ret = cal_save();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Error al guardar calibracion en NVS: %s", esp_err_to_name(ret));
            err = CALIB_ERR_NVS;
        }
    }
    sensor_send_ack(cmd, err, value);
}

/**
 * @brief En ERROR no se calibra: se descartan los comandos pendientes respondiendo el motivo.
 */
static void sensor_reject_calib(void)
{
    calib_cmd_t cmd;
    while (xQueueReceive(calib_cmd_queue, &cmd, 0) == pdTRUE) {
        sensor_send_ack(&cmd, CALIB_ERR_SISTEMA, 0.0f);
    }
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

static void sensor_init(void)
{
    state = SENSOR_STATE_IDLE;

    drv_ds18b20_config_t config = {
        .gpio_pin = SENSOR_DS18B20_GPIO,
        .resolution = SENSOR_DS18B20_RESOLUTION,
    };
    esp_err_t ret = drv_ds18b20_init(&config, &ds18b20_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar DS18B20: %s", esp_err_to_name(ret));
        ds18b20_handle = NULL;
    }

    cal_load();
    ESP_LOGW(TAG, "pH y TDS en el mismo recipiente interfieren (lazo de masa sin aislacion)");

    sensor_set_mode(xEventGroupGetBits(system_state_event_group) & SYSTEM_ALIM_BIT_BATERIA);
}

static float sensor_ema_alpha(uint32_t period_ms, float tau_s)
{
    return 1.0f - expf(-((float)period_ms / 1000.0f) / tau_s);
}

static TickType_t sensor_period(void)
{
    return pdMS_TO_TICKS(low_power ? TASK_SENSOR_PERIOD_BAT_MS : TASK_SENSOR_PERIOD_MS);
}

/**
 * @brief Ajusta el filtro de cada canal al período del modo y fuerza una medición inmediata.
 */
static void sensor_set_mode(bool bat)
{
    uint32_t period_ms = bat ? TASK_SENSOR_PERIOD_BAT_MS : TASK_SENSOR_PERIOD_MS;
    ch_ph.ema.alpha = sensor_ema_alpha(period_ms, SENSOR_EMA_TAU_PH_S);
    ch_tds.ema.alpha = sensor_ema_alpha(period_ms, SENSOR_EMA_TAU_TDS_S);
    ch_turb.ema.alpha = sensor_ema_alpha(period_ms, SENSOR_EMA_TAU_TURB_S);
    low_power = bat;
    last_wake = xTaskGetTickCount() - sensor_period();
}

/**
 * @brief Espera el período de medición. Un cambio de fuente interrumpe la espera
 *        y la medición se hace en ese momento con el período del modo nuevo.
 */
static void sensor_wait_period(void)
{
    EventBits_t other = low_power ? SYSTEM_ALIM_BIT_EXTERNA : SYSTEM_ALIM_BIT_BATERIA;
    TickType_t elapsed = xTaskGetTickCount() - last_wake;

    if (elapsed < sensor_period()) {
        EventBits_t bits = xEventGroupWaitBits(system_state_event_group, other, pdFALSE, pdFALSE,
                                               sensor_period() - elapsed);
        if (bits & other) {
            sensor_set_mode(!low_power);
        }
    } else if (xEventGroupGetBits(system_state_event_group) & other) {
        sensor_set_mode(!low_power);
    }
    last_wake = xTaskGetTickCount();
}

static void sensor_state_idle(void)
{
    sensor_wait_period();

    EventBits_t bits = xEventGroupGetBits(system_state_event_group);
    if (bits & SYSTEM_STATE_BIT_ERROR) {
        sensor_reject_calib();
        return;
    }
    state = SENSOR_STATE_MEDIR;
}

static void sensor_state_medir(void)
{
    working.t_us = esp_timer_get_time();
    working.valid_temp = (ds18b20_handle != NULL) &&
        (drv_ds18b20_read_temperature(ds18b20_handle, &working.temperatura_c) == ESP_OK);

    sensor_acquire_channel(&ch_ph);
    sensor_acquire_channel(&ch_tds);
    sensor_acquire_channel(&ch_turb);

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

    temp_comp_c = working.valid_temp ? working.temperatura_c : SENSOR_TEMP_REF_C;

    calib_cmd_t cmd;
    while (xQueueReceive(calib_cmd_queue, &cmd, 0) == pdTRUE) {
        sensor_process_calib(&cmd);
    }

    working.valid_ph = ch_ph.ok;
    working.valid_tds = ch_tds.ok;
    working.valid_ntu = ch_turb.ok;
    if (ch_ph.ok) {
        working.ph = sensor_ph_from_voltage(ch_ph.ema.y, temp_comp_c);
    }
    if (ch_tds.ok) {
        working.tds_ppm = sensor_tds_from_voltage(ch_tds.ema.y, temp_comp_c);
    }
    if (ch_turb.ok) {
        working.turbidez_ntu = sensor_ntu_from_voltage(ch_turb.ema.y);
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
