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
 *
 * Una calibración espera a que la lectura se estabilice sin frenar la medición: cada ciclo
 * alimenta una ventana de CAL_ESTAB_VENTANA lecturas. Temperatura (2 puntos) y pH (3 puntos)
 * forman una sesión en RAM que se guarda en NVS recién al completarse. Se calibra un sensor
 * a la vez: hay una sola espera y una sola sesión.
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

/* Comunes a las calibraciones */
#define CAL_ESTAB_VENTANA   10   /* lecturas (20 s) */
#define CAL_ESTAB_TIMEOUT_S 180
#define CAL_SESION_MAX_S    1800 /* vigencia de una sesión multipunto */
#define US_PER_S            1000000LL

/* Temperatura (DS18B20): T = a * T_raw + b */
#define TEMP_CAL_A_DEFAULT         1.0f
#define TEMP_CAL_B_DEFAULT         0.0f
#define TEMP_CAL_A_MIN             0.97f
#define TEMP_CAL_A_MAX             1.03f
#define TEMP_CAL_B_MAX_C           1.5f /* ± */
#define TEMP_CAL_REF_BAJO_C        0.0f /* baño de hielo */
#define TEMP_CAL_BAJO_DESVIO_MAX_C 2.0f
#define TEMP_CAL_REF_ALTO_MIN_C    35.0f
#define TEMP_CAL_REF_ALTO_MAX_C    45.0f
#define TEMP_CAL_SEPARACION_MIN_C  25.0f
#define TEMP_CAL_ESTAB_BANDA_C     0.125f /* 2 pasos del DS18B20 a 12 bits */

/* pH (PH-4502C, trimpot de offset en 1,65 V con el BNC en cortocircuito) */
#define PH_DEFAULT_V7         1.65f
#define PH_DEFAULT_SLOPE      (-0.177f) /* V/pH a 25 °C: sin calibrar y referencia del % */
#define PH_CAL_V7_TOL         0.15f
#define PH_CAL_PEND_MIN_PCT   85.0f
#define PH_CAL_PEND_MAX_PCT   105.0f
#define PH_CAL_SIMETRIA_MIN   0.85f
#define PH_CAL_SIMETRIA_MAX   1.15f
#define PH_CAL_VENTANA_BUFFER_V 0.25f /* alrededor de la tensión nominal de cada buffer */
#define PH_CAL_ESTAB_BANDA_V  0.002f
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
#define TDS_CAL_ESTAB_BANDA_V 0.005f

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
#define TURB_CAL_ESTAB_BANDA_V 0.002f /* en la salida del módulo */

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
 * @brief Ventana circular de las últimas lecturas, para el criterio de estabilidad.
 */
typedef struct {
    float x[CAL_ESTAB_VENTANA];
    uint8_t n;
    uint8_t i;
} cal_window_t;

/**
 * @brief Espera de estabilidad de un comando de punto.
 *
 * w_x: magnitud que decide (T_raw en temperatura, V en pH y TDS, V_s en turbidez).
 * w_t: temperatura corregida de la solución (pH, TDS y turbidez).
 */
typedef struct {
    bool activa;
    calib_cmd_t cmd;
    int64_t t_inicio_us;
    cal_window_t w_x;
    cal_window_t w_t;
} cal_espera_t;

#define PH_CAL_NPUNTOS 3 /* índice: 0 = pH 4, 1 = pH 7, 2 = pH 10 */
#define PH_CAL_PUNTOS_ALL (CALIB_POINT_BIT(CALIB_POINT_PH_4) | CALIB_POINT_BIT(CALIB_POINT_PH_7) | \
                           CALIB_POINT_BIT(CALIB_POINT_PH_10))

/**
 * @brief Sesión multipunto (temperatura o pH): puntos tomados, en RAM hasta completarse.
 */
typedef struct {
    bool abierta;
    calib_sensor_t sensor;
    uint8_t puntos;      /* máscara CALIB_POINT_BIT */
    int64_t t_inicio_us; /* primer punto */
    float temp_bajo_raw_c;
    float ph_v[PH_CAL_NPUNTOS];
    float ph_t[PH_CAL_NPUNTOS];
} cal_sesion_t;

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

static cal_espera_t espera;
static cal_sesion_t sesion;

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
        .sesion = { .abierta = sesion.abierta, .sensor = sesion.sensor, .puntos = sesion.puntos },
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

/**
 * @brief Temperatura, punto bajo: T_raw en el baño de hielo. Queda en la sesión.
 */
static calib_err_t cal_temp_bajo(float t_raw, calib_ack_t *ack)
{
    ack->value = t_raw;
    if (fabsf(t_raw - TEMP_CAL_REF_BAJO_C) > TEMP_CAL_BAJO_DESVIO_MAX_C) {
        return CALIB_ERR_NO_CORRESPONDE;
    }
    sesion = (cal_sesion_t){
        .abierta = true, .sensor = CALIB_SENSOR_TEMP, .puntos = CALIB_POINT_BIT(CALIB_POINT_TEMP_BAJO),
        .t_inicio_us = esp_timer_get_time(), .temp_bajo_raw_c = t_raw,
    };
    return CALIB_ERR_NONE;
}

/**
 * @brief Temperatura, punto alto: recta por (T_raw_bajo, 0 °C) y (T_raw_alto, termómetro).
 *        Si se rechaza, la sesión se conserva para repetir el punto alto.
 */
static calib_err_t cal_temp_alto(float t_raw, float t_ref, calib_ack_t *ack)
{
    if (!sesion.abierta || sesion.sensor != CALIB_SENSOR_TEMP) {
        return CALIB_ERR_FALTA_BAJO;
    }
    float t_bajo = sesion.temp_bajo_raw_c;
    if (t_raw - t_bajo < TEMP_CAL_SEPARACION_MIN_C) {
        return CALIB_ERR_PUNTOS_CERCANOS;
    }
    cal_temp_t rec = {
        .ganancia = (t_ref - TEMP_CAL_REF_BAJO_C) / (t_raw - t_bajo),
        .lectura_0_c = t_bajo, .lectura_40_c = t_raw, .termometro_40_c = t_ref,
    };
    rec.offset_c = TEMP_CAL_REF_BAJO_C - rec.ganancia * t_bajo;
    ack->value = rec.ganancia;
    ack->aux[0] = rec.offset_c;
    if (!cal_temp_valid(&rec)) {
        ESP_LOGW(TAG, "Calibracion temperatura rechazada: a=%.4f b=%.3f", rec.ganancia, rec.offset_c);
        return CALIB_ERR_RANGO;
    }
    calib_err_t err = cal_store(CALIB_SENSOR_TEMP, &rec);
    if (err == CALIB_ERR_NONE) {
        sesion.abierta = false;
    }
    return err;
}

static int ph_point_index(calib_point_t point)
{
    switch (point) {
        case CALIB_POINT_PH_4:  return 0;
        case CALIB_POINT_PH_7:  return 1;
        case CALIB_POINT_PH_10: return 2;
        default:                return -1;
    }
}

static const float PH_BUFFERS[PH_CAL_NPUNTOS] = { 4.0f, 7.0f, 10.0f };

/**
 * @brief Pendiente de un tramo llevada a 25 °C con la temperatura media de sus dos puntos.
 */
static float ph_slope_25(float v, float v7, float ph, float t, float t7)
{
    float t_media = 0.5f * (t + t7);
    return ((v - v7) / (ph - 7.0f)) * (SENSOR_TEMP_REF_C + KELVIN_OFFSET) / (t_media + KELVIN_OFFSET);
}

/**
 * @brief pH: guarda el punto en la sesión y, con los tres, calcula y valida el conjunto.
 *        Si el conjunto se rechaza, la sesión se conserva para repetir un punto.
 */
static calib_err_t cal_ph_point(calib_point_t point, float v, float t, calib_ack_t *ack)
{
    int idx = ph_point_index(point);
    ack->value = v;
    ack->temp = t;
    if (idx < 0) {
        return CALIB_ERR_PUNTO_INVALIDO;
    }
    if (!in_range(t, SOL_CAL_T_MIN_C, SOL_CAL_T_MAX_C)) {
        return CALIB_ERR_TEMP_RANGO;
    }
    float v_nominal = PH_DEFAULT_V7 + PH_DEFAULT_SLOPE * (PH_BUFFERS[idx] - 7.0f);
    if (fabsf(v - v_nominal) > PH_CAL_VENTANA_BUFFER_V) {
        return CALIB_ERR_NO_CORRESPONDE;
    }

    if (!sesion.abierta) {
        sesion = (cal_sesion_t){ .abierta = true, .sensor = CALIB_SENSOR_PH, .t_inicio_us = esp_timer_get_time() };
    }
    sesion.ph_v[idx] = v;
    sesion.ph_t[idx] = t;
    sesion.puntos |= CALIB_POINT_BIT(point);
    ack->has_faltan = true;
    ack->faltan = PH_CAL_PUNTOS_ALL & ~sesion.puntos;
    if (ack->faltan != 0) {
        return CALIB_ERR_NONE;
    }

    cal_ph_t rec = {
        .tension_ph7_v = sesion.ph_v[1],
        .pendiente_acida_v_ph = ph_slope_25(sesion.ph_v[0], sesion.ph_v[1], 4.0f, sesion.ph_t[0], sesion.ph_t[1]),
        .pendiente_basica_v_ph = ph_slope_25(sesion.ph_v[2], sesion.ph_v[1], 10.0f, sesion.ph_t[2], sesion.ph_t[1]),
        .tension_ph4_v = sesion.ph_v[0], .tension_ph10_v = sesion.ph_v[2],
        .temp_ph4_c = sesion.ph_t[0], .temp_ph7_c = sesion.ph_t[1], .temp_ph10_c = sesion.ph_t[2],
    };
    ack->aux[0] = rec.tension_ph7_v;
    ack->aux[1] = ph_slope_pct(rec.pendiente_acida_v_ph);
    ack->aux[2] = ph_slope_pct(rec.pendiente_basica_v_ph);
    if (!cal_ph_valid(&rec)) {
        ESP_LOGW(TAG, "Calibracion pH rechazada: V7=%.3f V, pendientes %.1f %% / %.1f %%",
                 rec.tension_ph7_v, ack->aux[1], ack->aux[2]);
        return CALIB_ERR_RANGO;
    }
    calib_err_t err = cal_store(CALIB_SENSOR_PH, &rec);
    if (err == CALIB_ERR_NONE) {
        sesion.abierta = false;
    }
    return err;
}

/*******************************************
 *      CALIBRACIÓN: ESPERA DE ESTABILIDAD
 ******************************************/

static void cal_window_push(cal_window_t *w, float x)
{
    w->x[w->i] = x;
    w->i = (w->i + 1) % CAL_ESTAB_VENTANA;
    if (w->n < CAL_ESTAB_VENTANA) {
        w->n++;
    }
}

/**
 * @brief Estable: ventana llena y max − min <= banda.
 */
static bool cal_window_stable(const cal_window_t *w, float banda)
{
    if (w->n < CAL_ESTAB_VENTANA) {
        return false;
    }
    float min = w->x[0], max = w->x[0];
    for (int i = 1; i < w->n; i++) {
        if (w->x[i] < min) min = w->x[i];
        if (w->x[i] > max) max = w->x[i];
    }
    return (max - min) <= banda;
}

static float cal_window_mean(const cal_window_t *w)
{
    float sum = 0.0f;
    for (int i = 0; i < w->n; i++) {
        sum += w->x[i];
    }
    return (w->n > 0) ? sum / w->n : NAN;
}

/*******************************************
 *      COMANDOS DE CALIBRACIÓN
 ******************************************/

static void sensor_send_ack(calib_ack_t *ack, calib_err_t err)
{
    ack->err = err;
    ack->ok = (err == CALIB_ERR_NONE);

    ESP_LOGI(TAG, "Calibracion sensor=%d accion=%d punto=%d ref=%.2f -> %s err=%d valor=%.4f",
             ack->cmd.sensor, ack->cmd.action, ack->cmd.point, ack->cmd.ref,
             ack->esperando ? "esperando" : "final", err, ack->value);
    if (xQueueSend(calib_ack_queue, ack, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de respuestas de calibracion llena, respuesta descartada");
    }
}

static void sensor_send_result(const calib_cmd_t *cmd, calib_err_t err)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    sensor_send_ack(&ack, err);
}

/**
 * @brief Termina la espera en curso con un error (fallo, inestable, cancelado, sistema en error).
 */
static void cal_espera_abort(calib_err_t err)
{
    if (!espera.activa) {
        return;
    }
    espera.activa = false;
    sensor_send_result(&espera.cmd, err);
}

/**
 * @brief Huella de la sesión para detectar cambios que hay que publicar en el estado.
 */
static uint16_t cal_sesion_huella(void)
{
    return sesion.abierta ? (uint16_t)(0x100 | sesion.puntos) : 0;
}

/**
 * @brief Refleja la espera y la sesión en el event group (las consulta task_power).
 */
static void cal_sync_bits(void)
{
    EventBits_t bits = 0;
    if (espera.activa) {
        bits |= CALIB_BIT_ESPERA;
    }
    if (sesion.abierta) {
        bits |= (sesion.sensor == CALIB_SENSOR_TEMP) ? CALIB_BIT_SESION_TEMP : CALIB_BIT_SESION_PH;
    }
    xEventGroupClearBits(system_state_event_group, CALIB_BIT_SENSOR_ALL & ~bits);
    if (bits != 0) {
        xEventGroupSetBits(system_state_event_group, bits);
    }
}

static void cal_sesion_discard(calib_sensor_t sensor)
{
    if (sesion.abierta && sesion.sensor == sensor) {
        sesion.abierta = false;
        ESP_LOGI(TAG, "Sesion de calibracion del sensor %d descartada", sensor);
    }
}

/**
 * @brief Lectura estable: calcula, valida y guarda según el sensor.
 */
static void cal_espera_finish(void)
{
    const calib_cmd_t *cmd = &espera.cmd;
    float x = cal_window_mean(&espera.w_x);
    float t = cal_window_mean(&espera.w_t);
    uint16_t sesion_prev = cal_sesion_huella();
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    calib_err_t err;

    switch (cmd->sensor) {
        case CALIB_SENSOR_TEMP:
            err = (cmd->point == CALIB_POINT_TEMP_BAJO) ? cal_temp_bajo(x, &ack) : cal_temp_alto(x, cmd->ref, &ack);
            break;
        case CALIB_SENSOR_PH:
            err = cal_ph_point(cmd->point, x, t, &ack);
            break;
        case CALIB_SENSOR_TDS:
            err = cal_tds_compute(cmd->ref, x, t, &ack);
            break;
        case CALIB_SENSOR_TURB:
            err = cal_turb_compute(x, t, &ack);
            break;
        default:
            err = CALIB_ERR_PUNTO_INVALIDO;
            break;
    }
    espera.activa = false;
    sensor_send_ack(&ack, err);
    if (err == CALIB_ERR_NONE || cal_sesion_huella() != sesion_prev) {
        sensor_send_estado();
    }
}

/**
 * @brief Alimenta la espera con la medición del ciclo y decide: estable, inestable o fallo.
 */
static void cal_espera_update(void)
{
    if (!espera.activa) {
        return;
    }
    calib_sensor_t sensor = espera.cmd.sensor;
    float x;
    bool ok;
    float banda;
    switch (sensor) {
        case CALIB_SENSOR_TEMP:
            ok = working.valid_temp;
            x = working.temp_raw_c;
            banda = TEMP_CAL_ESTAB_BANDA_C;
            break;
        case CALIB_SENSOR_PH:
            ok = ch_ph.ok && working.valid_temp;
            x = ch_ph.ema.y;
            banda = PH_CAL_ESTAB_BANDA_V;
            break;
        case CALIB_SENSOR_TDS:
            ok = ch_tds.ok && working.valid_temp;
            x = ch_tds.ema.y;
            banda = TDS_CAL_ESTAB_BANDA_V;
            break;
        default:
            ok = ch_turb.ok && working.valid_temp;
            x = sensor_turb_v_sensor(ch_turb.ema.y);
            banda = TURB_CAL_ESTAB_BANDA_V;
            break;
    }
    if (!ok) {
        cal_espera_abort(CALIB_ERR_LECTURA);
        return;
    }
    cal_window_push(&espera.w_x, x);
    cal_window_push(&espera.w_t, working.temperatura_c);

    bool estable = cal_window_stable(&espera.w_x, banda);
    if (sensor == CALIB_SENSOR_PH || sensor == CALIB_SENSOR_TDS) {
        estable = estable && cal_window_stable(&espera.w_t, TEMP_CAL_ESTAB_BANDA_C);
    }
    if (estable) {
        cal_espera_finish();
    } else if (esp_timer_get_time() - espera.t_inicio_us > CAL_ESTAB_TIMEOUT_S * US_PER_S) {
        cal_espera_abort(CALIB_ERR_INESTABLE);
    }
}

/**
 * @brief Vence la sesión abierta a los CAL_SESION_MAX_S del primer punto (no durante una espera suya).
 */
static void cal_sesion_check_expiry(void)
{
    if (!sesion.abierta || (espera.activa && espera.cmd.sensor == sesion.sensor)) {
        return;
    }
    if (esp_timer_get_time() - sesion.t_inicio_us > CAL_SESION_MAX_S * US_PER_S) {
        ESP_LOGW(TAG, "Sesion de calibracion del sensor %d vencida", sesion.sensor);
        sesion.abierta = false;
        sensor_send_estado();
    }
}

/**
 * @brief Controles previos de un punto, antes de responder «esperando».
 */
static calib_err_t cal_point_precheck(const calib_cmd_t *cmd)
{
    if (espera.activa || (xEventGroupGetBits(system_state_event_group) & CALIB_BIT_BAT)) {
        return CALIB_ERR_OCUPADO;
    }
    if (sesion.abierta && sesion.sensor != cmd->sensor) {
        return (sesion.sensor == CALIB_SENSOR_TEMP) ? CALIB_ERR_SESION_TEMP : CALIB_ERR_SESION_PH;
    }
    switch (cmd->sensor) {
        case CALIB_SENSOR_TEMP:
            if (cmd->point == CALIB_POINT_TEMP_ALTO) {
                if (!sesion.abierta) {
                    return CALIB_ERR_FALTA_BAJO;
                }
                if (!in_range(cmd->ref, TEMP_CAL_REF_ALTO_MIN_C, TEMP_CAL_REF_ALTO_MAX_C)) {
                    return CALIB_ERR_REF_RANGO;
                }
            }
            return CALIB_ERR_NONE;
        case CALIB_SENSOR_PH:
            return (ph_point_index(cmd->point) < 0) ? CALIB_ERR_PUNTO_INVALIDO : CALIB_ERR_NONE;
        case CALIB_SENSOR_TDS:
            return in_range(cmd->ref, TDS_CAL_EC_MIN, TDS_CAL_EC_MAX) ? CALIB_ERR_NONE : CALIB_ERR_REF_RANGO;
        case CALIB_SENSOR_TURB:
            return CALIB_ERR_NONE;
        default:
            return CALIB_ERR_PUNTO_INVALIDO;
    }
}

static void cal_point_start(const calib_cmd_t *cmd)
{
    calib_err_t err = cal_point_precheck(cmd);
    if (err != CALIB_ERR_NONE) {
        sensor_send_result(cmd, err);
        return;
    }
    espera = (cal_espera_t){ .activa = true, .cmd = *cmd, .t_inicio_us = esp_timer_get_time() };

    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    ack.esperando = true;
    sensor_send_ack(&ack, CALIB_ERR_NONE);
}

/**
 * @brief Cancelar y restaurar fábrica: abortan la espera del mismo sensor y descartan su sesión.
 */
static void sensor_process_calib(const calib_cmd_t *cmd)
{
    if (cmd->action == CALIB_ACTION_POINT) {
        cal_point_start(cmd);
        return;
    }

    if (espera.activa && espera.cmd.sensor == cmd->sensor) {
        cal_espera_abort(CALIB_ERR_CANCELADO);
    }
    uint16_t sesion_prev = cal_sesion_huella();
    cal_sesion_discard(cmd->sensor);

    calib_err_t err = (cmd->action == CALIB_ACTION_RESET) ? cal_reset(cmd->sensor) : CALIB_ERR_NONE;
    sensor_send_result(cmd, err);
    if (cmd->action == CALIB_ACTION_RESET || cal_sesion_huella() != sesion_prev) {
        sensor_send_estado();
    }
}

/**
 * @brief En ERROR no se calibra: se aborta la espera y se rechazan los comandos pendientes.
 */
static void sensor_reject_calib(void)
{
    cal_espera_abort(CALIB_ERR_SISTEMA);

    calib_cmd_t cmd;
    while (xQueueReceive(calib_cmd_queue, &cmd, 0) == pdTRUE) {
        sensor_send_result(&cmd, CALIB_ERR_SISTEMA);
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

    /* En ERROR se sigue midiendo (validez por sensor) pero no se calibra. Antes de los
     * comandos: una espera que empieza en este ciclo toma lecturas desde el próximo. */
    if (xEventGroupGetBits(system_state_event_group) & SYSTEM_STATE_BIT_ERROR) {
        sensor_reject_calib();
    } else {
        cal_espera_update();
        calib_cmd_t cmd;
        while (xQueueReceive(calib_cmd_queue, &cmd, 0) == pdTRUE) {
            sensor_process_calib(&cmd);
        }
    }
    cal_sesion_check_expiry();
    cal_sync_bits();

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
