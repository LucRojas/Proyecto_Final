/**
 * @file task_sensor.c
 * @brief Tarea de adquisición, acondicionamiento y publicación de mediciones de sensores.
 *
 * Por canal analógico: ráfaga de muestras -> media recortada -> pasabajos de primer orden
 * (en tensión) -> conversión a unidad física con compensación por temperatura.
 *
 * Calibración: un registro NVS por sensor (namespace "sensor_cal", claves temp/ph/tds/turb)
 * con las constantes que se usan para medir y las mediciones de las que salieron. Al arrancar
 * las constantes se validan con los mismos límites de la calibración; si no pasan, valores
 * de fábrica. Procedimiento y contrato: 04-LinuxEmbebido/calibracion/.
 *
 * Mide cada 2 s con cualquier fuente: el consumo lo dominan los periféricos, no la
 * cadencia de medición.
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
#include <string.h>

#define TASK_SENSOR_PERIOD_MS 2000

#define SENSOR_CHANNEL_TDS      0
#define SENSOR_CHANNEL_PH       1
#define SENSOR_CHANNEL_TURBIDEZ 2

#define SENSOR_ADC_PGA  ADS1115_PGA_4_096V
#define SENSOR_ADC_VREF 4.096f

#define SENSOR_NSAMP 10
#define SENSOR_TRIM  2

/* Pasabajos de primer orden: alpha = 1 - exp(-T/tau), con T = TASK_SENSOR_PERIOD_MS */
#define SENSOR_EMA_TAU_PH_S   10.7f
#define SENSOR_EMA_TAU_TDS_S  10.7f
#define SENSOR_EMA_TAU_TURB_S 7.0f

#define SENSOR_DS18B20_GPIO       GPIO_NUM_4
#define SENSOR_DS18B20_RESOLUTION 12
#define SENSOR_TEMP_REF_C         25.0f
#define KELVIN_OFFSET             273.15f

/* Temperatura (DS18B20): T = a * T_raw + b */
#define TEMP_CAL_A_DEFAULT 1.0f
#define TEMP_CAL_B_DEFAULT 0.0f
#define TEMP_CAL_A_MIN     0.97f
#define TEMP_CAL_A_MAX     1.03f
#define TEMP_CAL_B_MAX_C   1.5f /* ± */

/* pH (PH-4502C, trimpot de offset en 1,65 V con el BNC en cortocircuito) */
#define PH_DEFAULT_V7         1.65f
#define PH_DEFAULT_SLOPE      (-0.177f) /* V/pH a 25 °C: sin calibrar y referencia del % */
#define PH_CAL_V7_TOL         0.15f
#define PH_CAL_PEND_MIN_PCT   85.0f
#define PH_CAL_PEND_MAX_PCT   105.0f
#define PH_CAL_SIMETRIA_MIN   0.85f
#define PH_CAL_SIMETRIA_MAX   1.15f
#define PH_MIN                0.0f
#define PH_MAX                14.0f

/* Temperatura admitida de las soluciones de calibración (pH, TDS, turbidez) */
#define SOL_CAL_T_MIN_C 22.0f
#define SOL_CAL_T_MAX_C 28.0f

/* TDS (DFRobot SEN0244, librería GravityTDS) */
#define TDS_DEFAULT_K     1.0f
#define TDS_K_MIN         0.7f
#define TDS_K_MAX         1.3f
#define TDS_TEMP_COEF     0.02f /* 2 %/°C */
#define TDS_FACTOR        0.5f  /* convención TDS/EC (DFRobot); subestima en aguas naturales */
#define TDS_POLY_A3       133.42f
#define TDS_POLY_A2       (-255.86f)
#define TDS_POLY_A1       857.39f
#define TDS_V_SATURACION  2.25f /* salida del módulo saturada (V) */
#define TDS_CAL_EC_MIN    500.0f  /* uS/cm */
#define TDS_CAL_EC_MAX    2000.0f
#define TDS_CAL_V_MIN     0.2f    /* por debajo: sonda fuera del agua */

/* Turbidez (DFRobot SEN0189 a 5 V, divisor 1/2 hacia el ADC) */
#define TURB_DIVIDER_RATIO    2.0f
#define TURB_V_CLEAR_NOMINAL  4.2f
#define TURB_V_CLEAR_MIN      3.9f
#define TURB_V_CLEAR_MAX      4.5f
#define TURB_V_CURVE_MIN      2.5f
#define TURB_NTU_MAX          3000.0f
#define TURB_POLY_A2          (-1120.4f)
#define TURB_POLY_A1          5742.3f
#define TURB_POLY_A0          (-4352.9f)

#define CAL_NVS_NAMESPACE  "sensor_cal"
#define CAL_NVS_KEY_LEGACY "cal" /* esquema anterior (un blob para pH, TDS y turbidez): se descarta */

#define CAL_SENSOR_N (CALIB_SENSOR_TURB + 1) /* sensores de esta tarea */

static const char *TAG = "TASK_SENSOR";

typedef enum {
    SENSOR_STATE_IDLE = 0,
    SENSOR_STATE_MEDIR,
    SENSOR_STATE_PROCESAR,
    SENSOR_STATE_PUBLICAR,
} sensor_state_t;

/* Registros NVS: constantes (se usan para medir) y mediciones (registro de la calibración). */
typedef struct {
    float ganancia;
    float offset_c;
    float lectura_0_c;
    float lectura_40_c;
    float termometro_40_c;
} cal_temp_t;

typedef struct {
    float tension_ph7_v;
    float pendiente_acida_v_ph;  /* a 25 °C */
    float pendiente_basica_v_ph; /* a 25 °C */
    float tension_ph4_v;
    float tension_ph10_v;
    float temp_ph4_c;
    float temp_ph7_c;
    float temp_ph10_c;
} cal_ph_t;

typedef struct {
    float constante_k;
    float ec_patron_uscm;
    float tension_patron_v;
    float temp_patron_c;
} cal_tds_t;

typedef struct {
    float tension_agua_limpia_v;
    float temp_agua_limpia_c;
} cal_turb_t;

/**
 * @brief Calibración de un sensor: registro en RAM, clave NVS y sus reglas.
 */
typedef struct {
    const char *key;
    void *rec;
    size_t size;
    bool calibrado;
    void (*set_defaults)(void *rec);
    bool (*valid)(const void *rec);
} cal_entry_t;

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
static TickType_t last_wake;
static float temp_comp_c;

static cal_temp_t cal_temp;
static cal_ph_t cal_ph;
static cal_tds_t cal_tds;
static cal_turb_t cal_turb;

static sensor_channel_t ch_ph   = { .channel = SENSOR_CHANNEL_PH };
static sensor_channel_t ch_tds  = { .channel = SENSOR_CHANNEL_TDS };
static sensor_channel_t ch_turb = { .channel = SENSOR_CHANNEL_TURBIDEZ };

/*******************************************
 *      CALIBRACIÓN: VALORES DE FÁBRICA Y VALIDACIÓN
 ******************************************/

static void cal_temp_defaults(void *rec)
{
    *(cal_temp_t *)rec = (cal_temp_t){
        .ganancia = TEMP_CAL_A_DEFAULT, .offset_c = TEMP_CAL_B_DEFAULT,
        .lectura_0_c = NAN, .lectura_40_c = NAN, .termometro_40_c = NAN,
    };
}

static void cal_ph_defaults(void *rec)
{
    *(cal_ph_t *)rec = (cal_ph_t){
        .tension_ph7_v = PH_DEFAULT_V7,
        .pendiente_acida_v_ph = PH_DEFAULT_SLOPE, .pendiente_basica_v_ph = PH_DEFAULT_SLOPE,
        .tension_ph4_v = NAN, .tension_ph10_v = NAN,
        .temp_ph4_c = NAN, .temp_ph7_c = NAN, .temp_ph10_c = NAN,
    };
}

static void cal_tds_defaults(void *rec)
{
    *(cal_tds_t *)rec = (cal_tds_t){
        .constante_k = TDS_DEFAULT_K, .ec_patron_uscm = NAN, .tension_patron_v = NAN, .temp_patron_c = NAN,
    };
}

static void cal_turb_defaults(void *rec)
{
    *(cal_turb_t *)rec = (cal_turb_t){ .tension_agua_limpia_v = TURB_V_CLEAR_NOMINAL, .temp_agua_limpia_c = NAN };
}

static bool in_range(float x, float min, float max)
{
    return isfinite(x) && x >= min && x <= max;
}

static float ph_slope_pct(float slope_v_ph)
{
    return 100.0f * slope_v_ph / PH_DEFAULT_SLOPE;
}

static bool cal_temp_valid(const void *rec)
{
    const cal_temp_t *c = rec;
    return in_range(c->ganancia, TEMP_CAL_A_MIN, TEMP_CAL_A_MAX) &&
           in_range(c->offset_c, -TEMP_CAL_B_MAX_C, TEMP_CAL_B_MAX_C);
}

static bool cal_ph_slopes_valid(float s_acida, float s_basica)
{
    return in_range(ph_slope_pct(s_acida), PH_CAL_PEND_MIN_PCT, PH_CAL_PEND_MAX_PCT) &&
           in_range(ph_slope_pct(s_basica), PH_CAL_PEND_MIN_PCT, PH_CAL_PEND_MAX_PCT) &&
           in_range(s_acida / s_basica, PH_CAL_SIMETRIA_MIN, PH_CAL_SIMETRIA_MAX);
}

static bool cal_ph_valid(const void *rec)
{
    const cal_ph_t *c = rec;
    return cal_ph_slopes_valid(c->pendiente_acida_v_ph, c->pendiente_basica_v_ph) &&
           in_range(c->tension_ph7_v, PH_DEFAULT_V7 - PH_CAL_V7_TOL, PH_DEFAULT_V7 + PH_CAL_V7_TOL);
}

static bool cal_tds_valid(const void *rec)
{
    return in_range(((const cal_tds_t *)rec)->constante_k, TDS_K_MIN, TDS_K_MAX);
}

static bool cal_turb_valid(const void *rec)
{
    return in_range(((const cal_turb_t *)rec)->tension_agua_limpia_v, TURB_V_CLEAR_MIN, TURB_V_CLEAR_MAX);
}

static cal_entry_t cal_entries[CAL_SENSOR_N] = {
    [CALIB_SENSOR_TEMP] = { "temp", &cal_temp, sizeof(cal_temp), false, cal_temp_defaults, cal_temp_valid },
    [CALIB_SENSOR_PH]   = { "ph",   &cal_ph,   sizeof(cal_ph),   false, cal_ph_defaults,   cal_ph_valid },
    [CALIB_SENSOR_TDS]  = { "tds",  &cal_tds,  sizeof(cal_tds),  false, cal_tds_defaults,  cal_tds_valid },
    [CALIB_SENSOR_TURB] = { "turb", &cal_turb, sizeof(cal_turb), false, cal_turb_defaults, cal_turb_valid },
};

/*******************************************
 *      CALIBRACIÓN: NVS
 ******************************************/

static void cal_load_entry(nvs_handle_t h, cal_entry_t *e)
{
    e->set_defaults(e->rec);
    e->calibrado = false;

    uint8_t buf[sizeof(cal_ph_t)]; /* el registro más grande */
    size_t len = sizeof(buf);
    esp_err_t ret = nvs_get_blob(h, e->key, buf, &len);
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Calibracion '%s': sin calibrar, valores de fabrica", e->key);
        return;
    }
    if (ret != ESP_OK || len != e->size) {
        ESP_LOGE(TAG, "Calibracion '%s': registro invalido (%s, %u bytes), valores de fabrica",
                 e->key, esp_err_to_name(ret), (unsigned)len);
        return;
    }
    if (!e->valid(buf)) {
        ESP_LOGE(TAG, "Calibracion '%s': constantes fuera de los limites, valores de fabrica", e->key);
        return;
    }
    memcpy(e->rec, buf, e->size);
    e->calibrado = true;
}

static void cal_load(void)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo abrir NVS '%s': %s", CAL_NVS_NAMESPACE, esp_err_to_name(ret));
        for (int i = 0; i < CAL_SENSOR_N; i++) {
            cal_entries[i].set_defaults(cal_entries[i].rec);
            cal_entries[i].calibrado = false;
        }
        return;
    }
    if (nvs_erase_key(h, CAL_NVS_KEY_LEGACY) == ESP_OK) {
        nvs_commit(h);
        ESP_LOGW(TAG, "Se descarto la calibracion del esquema anterior ('%s')", CAL_NVS_KEY_LEGACY);
    }
    for (int i = 0; i < CAL_SENSOR_N; i++) {
        cal_load_entry(h, &cal_entries[i]);
    }
    nvs_close(h);
}

/**
 * @brief Guarda un registro nuevo y, solo si se pudo persistir, lo aplica.
 */
static calib_err_t cal_store(calib_sensor_t sensor, const void *rec)
{
    cal_entry_t *e = &cal_entries[sensor];
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = nvs_set_blob(h, e->key, rec, e->size);
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Calibracion '%s': error al guardar en NVS: %s", e->key, esp_err_to_name(ret));
        return CALIB_ERR_NVS;
    }
    memcpy(e->rec, rec, e->size);
    e->calibrado = true;
    return CALIB_ERR_NONE;
}

/**
 * @brief Restaurar fábrica: aplica los valores por defecto y borra la clave.
 */
static calib_err_t cal_reset(calib_sensor_t sensor)
{
    cal_entry_t *e = &cal_entries[sensor];
    e->set_defaults(e->rec);
    e->calibrado = false;

    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = nvs_erase_key(h, e->key);
        if (ret == ESP_ERR_NVS_NOT_FOUND) {
            ret = ESP_OK;
        }
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Calibracion '%s': error al borrar de NVS: %s", e->key, esp_err_to_name(ret));
        return CALIB_ERR_NVS;
    }
    return CALIB_ERR_NONE;
}

static void sensor_send_estado(void)
{
    calib_estado_sensor_t e = {
        .temp = { cal_entries[CALIB_SENSOR_TEMP].calibrado, cal_temp.ganancia, cal_temp.offset_c },
        .ph = {
            .calibrado = cal_entries[CALIB_SENSOR_PH].calibrado,
            .tension_ph7_v = cal_ph.tension_ph7_v,
            .pendiente_acida_v_ph = cal_ph.pendiente_acida_v_ph,
            .pendiente_basica_v_ph = cal_ph.pendiente_basica_v_ph,
            .pct_acida = ph_slope_pct(cal_ph.pendiente_acida_v_ph),
            .pct_basica = ph_slope_pct(cal_ph.pendiente_basica_v_ph),
        },
        .tds = { cal_entries[CALIB_SENSOR_TDS].calibrado, cal_tds.constante_k },
        .turb = { cal_entries[CALIB_SENSOR_TURB].calibrado, cal_turb.tension_agua_limpia_v },
        .sesion = { .abierta = false },
    };
    xQueueOverwrite(calib_estado_sensor_queue, &e);
}

/*******************************************
 *      CONVERSIONES
 ******************************************/

static float sensor_temp_corrected(float t_raw)
{
    return cal_temp.ganancia * t_raw + cal_temp.offset_c;
}

static float sensor_turb_v_sensor(float v_ain)
{
    return v_ain * TURB_DIVIDER_RATIO;
}

static float sensor_tds_poly(float v)
{
    return (TDS_POLY_A3 * v * v * v) + (TDS_POLY_A2 * v * v) + (TDS_POLY_A1 * v);
}

/**
 * @brief pH por tramos (ácido: V >= V7, básico: V < V7). Las pendientes están a 25 °C y se
 *        escalan con la temperatura absoluta (Nernst), con el punto isopotencial en pH 7.
 */
static float sensor_ph_from_voltage(float v, float temp_c)
{
    float s25 = (v >= cal_ph.tension_ph7_v) ? cal_ph.pendiente_acida_v_ph : cal_ph.pendiente_basica_v_ph;
    float slope = s25 * (temp_c + KELVIN_OFFSET) / (SENSOR_TEMP_REF_C + KELVIN_OFFSET);

    float ph = 7.0f + (v - cal_ph.tension_ph7_v) / slope;
    if (ph < PH_MIN) ph = PH_MIN;
    if (ph > PH_MAX) ph = PH_MAX;
    return ph;
}

static float sensor_tds_from_voltage(float v, float temp_c)
{
    float ec = sensor_tds_poly(v) * cal_tds.constante_k;
    float ec25 = ec / (1.0f + TDS_TEMP_COEF * (temp_c - SENSOR_TEMP_REF_C));
    float tds = ec25 * TDS_FACTOR;
    return (tds < 0.0f) ? 0.0f : tds;
}

static float sensor_ntu_from_voltage(float v_ain)
{
    float v = sensor_turb_v_sensor(v_ain) + (TURB_V_CLEAR_NOMINAL - cal_turb.tension_agua_limpia_v);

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
 *      CALIBRACIÓN: CÁLCULO DE CADA SENSOR
 ******************************************/

/**
 * @brief TDS: K = EC_ref · (1 + 0,02·(T − 25)) / poly(V). Llena la respuesta con K, V y T.
 */
static calib_err_t cal_tds_compute(float ec_ref, float v, float t, calib_ack_t *ack)
{
    ack->aux[0] = v;
    ack->temp = t;
    if (!in_range(t, SOL_CAL_T_MIN_C, SOL_CAL_T_MAX_C)) {
        return CALIB_ERR_TEMP_RANGO;
    }
    if (!in_range(v, TDS_CAL_V_MIN, TDS_V_SATURACION)) {
        return CALIB_ERR_RANGO_SENSOR;
    }
    cal_tds_t rec = {
        .constante_k = ec_ref * (1.0f + TDS_TEMP_COEF * (t - SENSOR_TEMP_REF_C)) / sensor_tds_poly(v),
        .ec_patron_uscm = ec_ref, .tension_patron_v = v, .temp_patron_c = t,
    };
    ack->value = rec.constante_k;
    if (!cal_tds_valid(&rec)) {
        ESP_LOGW(TAG, "Calibracion TDS rechazada: K=%.3f fuera de [%.2f, %.2f]", rec.constante_k, TDS_K_MIN, TDS_K_MAX);
        return CALIB_ERR_RANGO;
    }
    return cal_store(CALIB_SENSOR_TDS, &rec);
}

/**
 * @brief Turbidez: V_limpia = tensión en la salida del módulo con agua destilada (0 NTU).
 */
static calib_err_t cal_turb_compute(float v_s, float t, calib_ack_t *ack)
{
    ack->value = v_s;
    ack->temp = t;
    if (!in_range(t, SOL_CAL_T_MIN_C, SOL_CAL_T_MAX_C)) {
        return CALIB_ERR_TEMP_RANGO;
    }
    cal_turb_t rec = { .tension_agua_limpia_v = v_s, .temp_agua_limpia_c = t };
    if (!cal_turb_valid(&rec)) {
        ESP_LOGW(TAG, "Calibracion turbidez rechazada: V_limpia=%.3f V fuera de [%.1f, %.1f]",
                 v_s, TURB_V_CLEAR_MIN, TURB_V_CLEAR_MAX);
        return CALIB_ERR_RANGO;
    }
    return cal_store(CALIB_SENSOR_TURB, &rec);
}

/*******************************************
 *      COMANDOS DE CALIBRACIÓN
 ******************************************/

static void sensor_send_ack(calib_ack_t *ack, calib_err_t err)
{
    ack->err = err;
    ack->ok = (err == CALIB_ERR_NONE);

    ESP_LOGI(TAG, "Calibracion sensor=%d accion=%d punto=%d ref=%.2f -> err=%d valor=%.4f",
             ack->cmd.sensor, ack->cmd.action, ack->cmd.point, ack->cmd.ref, err, ack->value);
    xQueueSend(calib_ack_queue, ack, 0);
}

/* Transitorio hasta la espera de estabilidad: TDS y turbidez se calibran con la lectura actual. */
static calib_err_t sensor_calib_point(const calib_cmd_t *cmd, calib_ack_t *ack)
{
    switch (cmd->sensor) {
        case CALIB_SENSOR_TDS:
            if (!in_range(cmd->ref, TDS_CAL_EC_MIN, TDS_CAL_EC_MAX)) {
                return CALIB_ERR_REF_RANGO;
            }
            if (!ch_tds.ok || !working.valid_temp) {
                return CALIB_ERR_LECTURA;
            }
            return cal_tds_compute(cmd->ref, ch_tds.ema.y, temp_comp_c, ack);
        case CALIB_SENSOR_TURB:
            if (!ch_turb.ok || !working.valid_temp) {
                return CALIB_ERR_LECTURA;
            }
            return cal_turb_compute(sensor_turb_v_sensor(ch_turb.ema.y), temp_comp_c, ack);
        default:
            return CALIB_ERR_PUNTO_INVALIDO;
    }
}

static void sensor_process_calib(const calib_cmd_t *cmd)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    calib_err_t err;

    switch (cmd->action) {
        case CALIB_ACTION_RESET:
            err = cal_reset(cmd->sensor);
            break;
        case CALIB_ACTION_POINT:
            err = sensor_calib_point(cmd, &ack);
            break;
        default:
            err = CALIB_ERR_PUNTO_INVALIDO;
            break;
    }
    sensor_send_ack(&ack, err);
    if (err == CALIB_ERR_NONE) {
        sensor_send_estado();
    }
}

/**
 * @brief En ERROR no se calibra: se descartan los comandos pendientes respondiendo el motivo.
 */
static void sensor_reject_calib(void)
{
    calib_cmd_t cmd;
    while (xQueueReceive(calib_cmd_queue, &cmd, 0) == pdTRUE) {
        calib_ack_t ack;
        calib_ack_init(&ack, &cmd);
        sensor_send_ack(&ack, CALIB_ERR_SISTEMA);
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

static float sensor_ema_alpha(float tau_s)
{
    return 1.0f - expf(-(TASK_SENSOR_PERIOD_MS / 1000.0f) / tau_s);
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
    sensor_send_estado();
    ESP_LOGW(TAG, "pH y TDS en el mismo recipiente interfieren (lazo de masa sin aislacion)");

    ch_ph.ema.alpha = sensor_ema_alpha(SENSOR_EMA_TAU_PH_S);
    ch_tds.ema.alpha = sensor_ema_alpha(SENSOR_EMA_TAU_TDS_S);
    ch_turb.ema.alpha = sensor_ema_alpha(SENSOR_EMA_TAU_TURB_S);
    last_wake = xTaskGetTickCount();
}

static void sensor_state_idle(void)
{
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_SENSOR_PERIOD_MS));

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
        (drv_ds18b20_read_temperature(ds18b20_handle, &working.temp_raw_c) == ESP_OK);
    if (working.valid_temp) {
        working.temperatura_c = sensor_temp_corrected(working.temp_raw_c);
    }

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
    working.v_ph = ch_ph.ema.y;
    working.v_tds = ch_tds.ema.y;
    working.v_turb = sensor_turb_v_sensor(ch_turb.ema.y);
    working.tds_saturado = ch_tds.ok && (ch_tds.ema.y > TDS_V_SATURACION);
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
