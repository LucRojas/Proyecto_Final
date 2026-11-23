/**
 * @file sensor_cal.c
 * @brief Calibración de los sensores de task_sensor: registros, espera de estabilidad,
 *        sesiones multipunto y cálculo de las constantes.
 *
 * Un registro NVS por sensor (cal_nvs, claves temp/ph/tds/turb) con las constantes que se
 * usan para medir y las mediciones de las que salieron. Al arrancar las constantes se validan
 * con los mismos límites de la calibración; si no pasan, valores de fábrica. Procedimiento y
 * contrato: 04-LinuxEmbebido/calibracion/.
 *
 * Una calibración espera a que la lectura se estabilice sin frenar la medición: cada ciclo
 * alimenta una ventana de CAL_ESTAB_VENTANA lecturas. Temperatura (2 puntos) y pH (3 puntos)
 * forman una sesión en RAM que se guarda en NVS recién al completarse. Se calibra un sensor
 * a la vez: hay una sola espera y una sola sesión.
 */

#include "sensor_cal.h"
#include "sensor_conv.h"
#include "cal_nvs.h"
#include "app_ipc.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <math.h>

/* Comunes a las calibraciones */
#define CAL_ESTAB_VENTANA   10   /* lecturas (20 s) */
#define CAL_ESTAB_TIMEOUT_S 180
#define CAL_SESION_MAX_S    1800 /* vigencia de una sesión multipunto */
#define US_POR_S            1000000LL

/* Temperatura (DS18B20): T = a * T_raw + b */
#define TEMP_CAL_A_FABRICA         1.0f
#define TEMP_CAL_B_FABRICA         0.0f
#define TEMP_CAL_A_MIN             0.97f
#define TEMP_CAL_A_MAX             1.03f
#define TEMP_CAL_B_MAX_C           1.5f /* ± */
#define TEMP_CAL_REF_BAJO_C        0.0f /* baño de hielo */
#define TEMP_CAL_BAJO_DESVIO_MAX_C 2.0f
#define TEMP_CAL_REF_ALTO_MIN_C    35.0f
#define TEMP_CAL_REF_ALTO_MAX_C    45.0f
#define TEMP_CAL_SEPARACION_MIN_C  25.0f
#define TEMP_CAL_ESTAB_BANDA_C     0.125f /* 2 pasos del DS18B20 a 12 bits */

/* pH */
#define PH_CAL_V7_TOL         0.15f
#define PH_CAL_PEND_MIN_PCT   85.0f
#define PH_CAL_PEND_MAX_PCT   105.0f
#define PH_CAL_SIMETRIA_MIN   0.85f
#define PH_CAL_SIMETRIA_MAX   1.15f
#define PH_CAL_VENTANA_BUFFER_V 0.25f /* alrededor de la tensión nominal de cada buffer */
#define PH_CAL_ESTAB_BANDA_V  0.002f

/* Temperatura admitida de las soluciones de calibración (pH, TDS, turbidez) */
#define SOL_CAL_T_MIN_C 22.0f
#define SOL_CAL_T_MAX_C 28.0f

/* TDS */
#define TDS_K_FABRICA     1.0f
#define TDS_K_MIN         0.7f
#define TDS_K_MAX         1.3f
#define TDS_CAL_EC_MIN    500.0f  /* uS/cm */
#define TDS_CAL_EC_MAX    2000.0f
#define TDS_CAL_V_MIN     0.2f    /* por debajo: sonda fuera del agua */
#define TDS_CAL_ESTAB_BANDA_V 0.005f

/* Turbidez (tensiones en la salida del módulo) */
#define TURB_V_LIMPIA_MIN      3.9f
#define TURB_V_LIMPIA_MAX      4.5f
#define TURB_CAL_ESTAB_BANDA_V 0.002f /* en la salida del módulo */

#define CAL_SENSORES_N (CALIB_SENSOR_TURB + 1) /* sensores de este módulo */

static const char *TAG = "SENSOR_CAL";

/**
 * @brief Ventana circular de las últimas lecturas, para el criterio de estabilidad.
 */
typedef struct {
    float x[CAL_ESTAB_VENTANA];
    uint8_t n;
    uint8_t i;
} cal_ventana_t;

/**
 * @brief Espera de estabilidad de un comando de punto.
 *
 * vent_x: magnitud que decide (T_raw en temperatura, V en pH y TDS, V_s en turbidez).
 * vent_t: temperatura corregida de la solución (pH, TDS y turbidez).
 */
typedef struct {
    bool activa;
    calib_comando_t cmd;
    int64_t t_inicio_us;
    cal_ventana_t vent_x;
    cal_ventana_t vent_t;
} cal_espera_t;

#define PH_CAL_NPUNTOS 3 /* índice: 0 = pH 4, 1 = pH 7, 2 = pH 10 */
#define PH_CAL_PUNTOS_TODOS (CALIB_PUNTO_BIT(CALIB_PUNTO_PH_4) | CALIB_PUNTO_BIT(CALIB_PUNTO_PH_7) | \
                           CALIB_PUNTO_BIT(CALIB_PUNTO_PH_10))

/**
 * @brief Sesión multipunto (temperatura o pH): puntos tomados, en RAM hasta completarse.
 */
typedef struct {
    bool abierta;
    calib_sensor_t sensor;
    uint8_t puntos;      /* máscara CALIB_PUNTO_BIT */
    int64_t t_inicio_us; /* primer punto */
    float temp_bajo_cruda_c;
    float ph_v[PH_CAL_NPUNTOS];
    float ph_t[PH_CAL_NPUNTOS];
} cal_sesion_t;

static cal_temp_t s_cal_temp;
static cal_ph_t s_cal_ph;
static cal_tds_t s_cal_tds;
static cal_turb_t s_cal_turb;

static cal_espera_t s_espera;
static cal_sesion_t s_sesion;

/*******************************************
 *      CALIBRACIÓN: VALORES DE FÁBRICA Y VALIDACIÓN
 ******************************************/

static void cal_temp_fabrica(void *reg)
{
    *(cal_temp_t *)reg = (cal_temp_t){
        .ganancia = TEMP_CAL_A_FABRICA, .offset_c = TEMP_CAL_B_FABRICA,
        .lectura_0_c = NAN, .lectura_40_c = NAN, .termometro_40_c = NAN,
    };
}

static void cal_ph_fabrica(void *reg)
{
    *(cal_ph_t *)reg = (cal_ph_t){
        .tension_ph7_v = PH_V7_FABRICA,
        .pendiente_acida_v_ph = PH_PENDIENTE_FABRICA, .pendiente_basica_v_ph = PH_PENDIENTE_FABRICA,
        .tension_ph4_v = NAN, .tension_ph10_v = NAN,
        .temp_ph4_c = NAN, .temp_ph7_c = NAN, .temp_ph10_c = NAN,
    };
}

static void cal_tds_fabrica(void *reg)
{
    *(cal_tds_t *)reg = (cal_tds_t){
        .constante_k = TDS_K_FABRICA, .ec_patron_uscm = NAN, .tension_patron_v = NAN, .temp_patron_c = NAN,
    };
}

static void cal_turb_fabrica(void *reg)
{
    *(cal_turb_t *)reg = (cal_turb_t){ .tension_agua_limpia_v = TURB_V_LIMPIA_NOMINAL, .temp_agua_limpia_c = NAN };
}

static bool en_rango(float x, float min, float max)
{
    return isfinite(x) && x >= min && x <= max;
}

static float ph_pendiente_pct(float pendiente_v_ph)
{
    return 100.0f * pendiente_v_ph / PH_PENDIENTE_FABRICA;
}

static bool cal_temp_valida(const void *reg)
{
    const cal_temp_t *c = reg;
    return en_rango(c->ganancia, TEMP_CAL_A_MIN, TEMP_CAL_A_MAX) &&
           en_rango(c->offset_c, -TEMP_CAL_B_MAX_C, TEMP_CAL_B_MAX_C);
}

static bool cal_ph_pendientes_validas(float p_acida, float p_basica)
{
    return en_rango(ph_pendiente_pct(p_acida), PH_CAL_PEND_MIN_PCT, PH_CAL_PEND_MAX_PCT) &&
           en_rango(ph_pendiente_pct(p_basica), PH_CAL_PEND_MIN_PCT, PH_CAL_PEND_MAX_PCT) &&
           en_rango(p_acida / p_basica, PH_CAL_SIMETRIA_MIN, PH_CAL_SIMETRIA_MAX);
}

static bool cal_ph_valida(const void *reg)
{
    const cal_ph_t *c = reg;
    return cal_ph_pendientes_validas(c->pendiente_acida_v_ph, c->pendiente_basica_v_ph) &&
           en_rango(c->tension_ph7_v, PH_V7_FABRICA - PH_CAL_V7_TOL, PH_V7_FABRICA + PH_CAL_V7_TOL);
}

static bool cal_tds_valida(const void *reg)
{
    return en_rango(((const cal_tds_t *)reg)->constante_k, TDS_K_MIN, TDS_K_MAX);
}

static bool cal_turb_valida(const void *reg)
{
    return en_rango(((const cal_turb_t *)reg)->tension_agua_limpia_v, TURB_V_LIMPIA_MIN, TURB_V_LIMPIA_MAX);
}

static cal_nvs_registro_t s_registros[CAL_SENSORES_N] = {
    [CALIB_SENSOR_TEMP] = { "temp", &s_cal_temp, sizeof(s_cal_temp), false, cal_temp_fabrica, cal_temp_valida },
    [CALIB_SENSOR_PH]   = { "ph",   &s_cal_ph,   sizeof(s_cal_ph),   false, cal_ph_fabrica,   cal_ph_valida },
    [CALIB_SENSOR_TDS]  = { "tds",  &s_cal_tds,  sizeof(s_cal_tds),  false, cal_tds_fabrica,  cal_tds_valida },
    [CALIB_SENSOR_TURB] = { "turb", &s_cal_turb, sizeof(s_cal_turb), false, cal_turb_fabrica, cal_turb_valida },
};

static calib_error_t cal_guardar(calib_sensor_t sensor, const void *reg)
{
    return (cal_nvs_guardar(&s_registros[sensor], reg) == ESP_OK) ? CALIB_ERR_NINGUNO : CALIB_ERR_NVS;
}

static calib_error_t cal_restaurar(calib_sensor_t sensor)
{
    return (cal_nvs_borrar(&s_registros[sensor]) == ESP_OK) ? CALIB_ERR_NINGUNO : CALIB_ERR_NVS;
}

static void cal_enviar_estado(void)
{
    calib_estado_sensor_t e = {
        .temp = { s_registros[CALIB_SENSOR_TEMP].calibrado, s_cal_temp.ganancia, s_cal_temp.offset_c },
        .ph = {
            .calibrado = s_registros[CALIB_SENSOR_PH].calibrado,
            .tension_ph7_v = s_cal_ph.tension_ph7_v,
            .pendiente_acida_v_ph = s_cal_ph.pendiente_acida_v_ph,
            .pendiente_basica_v_ph = s_cal_ph.pendiente_basica_v_ph,
            .pct_acida = ph_pendiente_pct(s_cal_ph.pendiente_acida_v_ph),
            .pct_basica = ph_pendiente_pct(s_cal_ph.pendiente_basica_v_ph),
        },
        .tds = { s_registros[CALIB_SENSOR_TDS].calibrado, s_cal_tds.constante_k },
        .turb = { s_registros[CALIB_SENSOR_TURB].calibrado, s_cal_turb.tension_agua_limpia_v },
        .sesion = { .abierta = s_sesion.abierta, .sensor = s_sesion.sensor, .puntos = s_sesion.puntos },
    };
    xQueueOverwrite(g_queue_calib_estado_sensor, &e);
}

/*******************************************
 *      CALIBRACIÓN: CÁLCULO DE CADA SENSOR
 ******************************************/

/**
 * @brief TDS: K = EC_ref · (1 + 0,02·(T − 25)) / poly(V). Llena la respuesta con K, V y T.
 */
static calib_error_t cal_tds_calcular(float ec_ref, float v, float t, calib_ack_t *ack)
{
    ack->aux[0] = v;
    ack->temp = t;
    if (!en_rango(t, SOL_CAL_T_MIN_C, SOL_CAL_T_MAX_C)) {
        return CALIB_ERR_TEMP_RANGO;
    }
    if (!en_rango(v, TDS_CAL_V_MIN, TDS_V_SATURACION)) {
        return CALIB_ERR_RANGO_SENSOR;
    }
    cal_tds_t reg = {
        .constante_k = ec_ref * (1.0f + TDS_COEF_TEMP * (t - SENSOR_TEMP_REF_C)) / sensor_conv_tds_pol(v),
        .ec_patron_uscm = ec_ref, .tension_patron_v = v, .temp_patron_c = t,
    };
    ack->valor = reg.constante_k;
    if (!cal_tds_valida(&reg)) {
        ESP_LOGW(TAG, "Calibracion TDS rechazada: K=%.3f fuera de [%.2f, %.2f]", reg.constante_k, TDS_K_MIN, TDS_K_MAX);
        return CALIB_ERR_RANGO;
    }
    return cal_guardar(CALIB_SENSOR_TDS, &reg);
}

/**
 * @brief Turbidez: V_limpia = tensión en la salida del módulo con agua destilada (0 NTU).
 */
static calib_error_t cal_turb_calcular(float v_s, float t, calib_ack_t *ack)
{
    ack->valor = v_s;
    ack->temp = t;
    if (!en_rango(t, SOL_CAL_T_MIN_C, SOL_CAL_T_MAX_C)) {
        return CALIB_ERR_TEMP_RANGO;
    }
    cal_turb_t reg = { .tension_agua_limpia_v = v_s, .temp_agua_limpia_c = t };
    if (!cal_turb_valida(&reg)) {
        ESP_LOGW(TAG, "Calibracion turbidez rechazada: V_limpia=%.3f V fuera de [%.1f, %.1f]",
                 v_s, TURB_V_LIMPIA_MIN, TURB_V_LIMPIA_MAX);
        return CALIB_ERR_RANGO;
    }
    return cal_guardar(CALIB_SENSOR_TURB, &reg);
}

/**
 * @brief Temperatura, punto bajo: T_raw en el baño de hielo. Queda en la sesión.
 */
static calib_error_t cal_temp_bajo(float t_raw, calib_ack_t *ack)
{
    ack->valor = t_raw;
    if (fabsf(t_raw - TEMP_CAL_REF_BAJO_C) > TEMP_CAL_BAJO_DESVIO_MAX_C) {
        return CALIB_ERR_NO_CORRESPONDE;
    }
    s_sesion = (cal_sesion_t){
        .abierta = true, .sensor = CALIB_SENSOR_TEMP, .puntos = CALIB_PUNTO_BIT(CALIB_PUNTO_TEMP_BAJO),
        .t_inicio_us = esp_timer_get_time(), .temp_bajo_cruda_c = t_raw,
    };
    return CALIB_ERR_NINGUNO;
}

/**
 * @brief Temperatura, punto alto: recta por (T_raw_bajo, 0 °C) y (T_raw_alto, termómetro).
 *        Si se rechaza, la sesión se conserva para repetir el punto alto.
 */
static calib_error_t cal_temp_alto(float t_raw, float t_ref, calib_ack_t *ack)
{
    if (!s_sesion.abierta || s_sesion.sensor != CALIB_SENSOR_TEMP) {
        return CALIB_ERR_FALTA_BAJO;
    }
    float t_bajo = s_sesion.temp_bajo_cruda_c;
    if (t_raw - t_bajo < TEMP_CAL_SEPARACION_MIN_C) {
        return CALIB_ERR_PUNTOS_CERCANOS;
    }
    cal_temp_t reg = {
        .ganancia = (t_ref - TEMP_CAL_REF_BAJO_C) / (t_raw - t_bajo),
        .lectura_0_c = t_bajo, .lectura_40_c = t_raw, .termometro_40_c = t_ref,
    };
    reg.offset_c = TEMP_CAL_REF_BAJO_C - reg.ganancia * t_bajo;
    ack->valor = reg.ganancia;
    ack->aux[0] = reg.offset_c;
    if (!cal_temp_valida(&reg)) {
        ESP_LOGW(TAG, "Calibracion temperatura rechazada: a=%.4f b=%.3f", reg.ganancia, reg.offset_c);
        return CALIB_ERR_RANGO;
    }
    calib_error_t err = cal_guardar(CALIB_SENSOR_TEMP, &reg);
    if (err == CALIB_ERR_NINGUNO) {
        s_sesion.abierta = false;
    }
    return err;
}

static int ph_indice_punto(calib_punto_t punto)
{
    switch (punto) {
        case CALIB_PUNTO_PH_4:  return 0;
        case CALIB_PUNTO_PH_7:  return 1;
        case CALIB_PUNTO_PH_10: return 2;
        default:                return -1;
    }
}

static const float PH_BUFFERS[PH_CAL_NPUNTOS] = { 4.0f, 7.0f, 10.0f };

/**
 * @brief Pendiente de un tramo llevada a 25 °C con la temperatura media de sus dos puntos.
 */
static float ph_pendiente_25(float v, float v7, float ph, float t, float t7)
{
    float t_media = 0.5f * (t + t7);
    return ((v - v7) / (ph - 7.0f)) * (SENSOR_TEMP_REF_C + KELVIN_OFFSET) / (t_media + KELVIN_OFFSET);
}

/**
 * @brief pH: guarda el punto en la sesión y, con los tres, calcula y valida el conjunto.
 *        Si el conjunto se rechaza, la sesión se conserva para repetir un punto.
 */
static calib_error_t cal_ph_punto(calib_punto_t punto, float v, float t, calib_ack_t *ack)
{
    int idx = ph_indice_punto(punto);
    ack->valor = v;
    ack->temp = t;
    if (idx < 0) {
        return CALIB_ERR_PUNTO_INVALIDO;
    }
    if (!en_rango(t, SOL_CAL_T_MIN_C, SOL_CAL_T_MAX_C)) {
        return CALIB_ERR_TEMP_RANGO;
    }
    float v_nominal = PH_V7_FABRICA + PH_PENDIENTE_FABRICA * (PH_BUFFERS[idx] - 7.0f);
    if (fabsf(v - v_nominal) > PH_CAL_VENTANA_BUFFER_V) {
        return CALIB_ERR_NO_CORRESPONDE;
    }

    if (!s_sesion.abierta) {
        s_sesion = (cal_sesion_t){ .abierta = true, .sensor = CALIB_SENSOR_PH, .t_inicio_us = esp_timer_get_time() };
    }
    s_sesion.ph_v[idx] = v;
    s_sesion.ph_t[idx] = t;
    s_sesion.puntos |= CALIB_PUNTO_BIT(punto);
    ack->hay_faltan = true;
    ack->faltan = PH_CAL_PUNTOS_TODOS & ~s_sesion.puntos;
    if (ack->faltan != 0) {
        return CALIB_ERR_NINGUNO;
    }

    cal_ph_t reg = {
        .tension_ph7_v = s_sesion.ph_v[1],
        .pendiente_acida_v_ph = ph_pendiente_25(s_sesion.ph_v[0], s_sesion.ph_v[1], 4.0f, s_sesion.ph_t[0], s_sesion.ph_t[1]),
        .pendiente_basica_v_ph = ph_pendiente_25(s_sesion.ph_v[2], s_sesion.ph_v[1], 10.0f, s_sesion.ph_t[2], s_sesion.ph_t[1]),
        .tension_ph4_v = s_sesion.ph_v[0], .tension_ph10_v = s_sesion.ph_v[2],
        .temp_ph4_c = s_sesion.ph_t[0], .temp_ph7_c = s_sesion.ph_t[1], .temp_ph10_c = s_sesion.ph_t[2],
    };
    ack->aux[0] = reg.tension_ph7_v;
    ack->aux[1] = ph_pendiente_pct(reg.pendiente_acida_v_ph);
    ack->aux[2] = ph_pendiente_pct(reg.pendiente_basica_v_ph);
    if (!cal_ph_valida(&reg)) {
        ESP_LOGW(TAG, "Calibracion pH rechazada: V7=%.3f V, pendientes %.1f %% / %.1f %%",
                 reg.tension_ph7_v, ack->aux[1], ack->aux[2]);
        return CALIB_ERR_RANGO;
    }
    calib_error_t err = cal_guardar(CALIB_SENSOR_PH, &reg);
    if (err == CALIB_ERR_NINGUNO) {
        s_sesion.abierta = false;
    }
    return err;
}

/*******************************************
 *      CALIBRACIÓN: ESPERA DE ESTABILIDAD
 ******************************************/

static void cal_ventana_agregar(cal_ventana_t *w, float x)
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
static bool cal_ventana_estable(const cal_ventana_t *w, float banda)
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

static float cal_ventana_media(const cal_ventana_t *w)
{
    float suma = 0.0f;
    for (int i = 0; i < w->n; i++) {
        suma += w->x[i];
    }
    return (w->n > 0) ? suma / w->n : NAN;
}

/*******************************************
 *      COMANDOS DE CALIBRACIÓN
 ******************************************/

static void cal_enviar_ack(calib_ack_t *ack, calib_error_t err)
{
    ack->err = err;
    ack->ok = (err == CALIB_ERR_NINGUNO);

    ESP_LOGI(TAG, "Calibracion sensor=%d accion=%d punto=%d ref=%.2f -> %s err=%d valor=%.4f",
             ack->cmd.sensor, ack->cmd.accion, ack->cmd.punto, ack->cmd.ref,
             ack->esperando ? "esperando" : "final", err, ack->valor);
    if (xQueueSend(g_queue_calib_ack, ack, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de respuestas de calibracion llena, respuesta descartada");
    }
}

static void cal_enviar_resultado(const calib_comando_t *cmd, calib_error_t err)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    cal_enviar_ack(&ack, err);
}

/**
 * @brief Termina la espera en curso con un error (fallo, inestable, cancelado, sistema en error).
 */
static void cal_espera_abortar(calib_error_t err)
{
    if (!s_espera.activa) {
        return;
    }
    s_espera.activa = false;
    cal_enviar_resultado(&s_espera.cmd, err);
}

/**
 * @brief Huella de la sesión para detectar cambios que hay que publicar en el estado.
 */
static uint16_t cal_sesion_huella(void)
{
    return s_sesion.abierta ? (uint16_t)(0x100 | s_sesion.puntos) : 0;
}

/**
 * @brief Refleja la espera y la sesión en el event group (las consulta task_alim).
 */
static void cal_sincronizar_bits(void)
{
    EventBits_t bits = 0;
    if (s_espera.activa) {
        bits |= CALIB_BIT_ESPERA;
    }
    if (s_sesion.abierta) {
        bits |= (s_sesion.sensor == CALIB_SENSOR_TEMP) ? CALIB_BIT_SESION_TEMP : CALIB_BIT_SESION_PH;
    }
    xEventGroupClearBits(g_event_group_sistema, CALIB_BIT_SENSOR_ALL & ~bits);
    if (bits != 0) {
        xEventGroupSetBits(g_event_group_sistema, bits);
    }
}

static void cal_sesion_descartar(calib_sensor_t sensor)
{
    if (s_sesion.abierta && s_sesion.sensor == sensor) {
        s_sesion.abierta = false;
        ESP_LOGI(TAG, "Sesion de calibracion del sensor %d descartada", sensor);
    }
}

/**
 * @brief Lectura estable: calcula, valida y guarda según el sensor.
 */
static void cal_espera_terminar(void)
{
    const calib_comando_t *cmd = &s_espera.cmd;
    float x = cal_ventana_media(&s_espera.vent_x);
    float t = cal_ventana_media(&s_espera.vent_t);
    uint16_t sesion_prev = cal_sesion_huella();
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    calib_error_t err;

    switch (cmd->sensor) {
        case CALIB_SENSOR_TEMP:
            err = (cmd->punto == CALIB_PUNTO_TEMP_BAJO) ? cal_temp_bajo(x, &ack) : cal_temp_alto(x, cmd->ref, &ack);
            break;
        case CALIB_SENSOR_PH:
            err = cal_ph_punto(cmd->punto, x, t, &ack);
            break;
        case CALIB_SENSOR_TDS:
            err = cal_tds_calcular(cmd->ref, x, t, &ack);
            break;
        case CALIB_SENSOR_TURB:
            err = cal_turb_calcular(x, t, &ack);
            break;
        default:
            err = CALIB_ERR_PUNTO_INVALIDO;
            break;
    }
    s_espera.activa = false;
    cal_enviar_ack(&ack, err);
    if (err == CALIB_ERR_NINGUNO || cal_sesion_huella() != sesion_prev) {
        cal_enviar_estado();
    }
}

/**
 * @brief Alimenta la espera con la medición del ciclo y decide: estable, inestable o fallo.
 */
static void cal_espera_actualizar(const sensor_cal_lectura_t *l)
{
    if (!s_espera.activa) {
        return;
    }
    calib_sensor_t sensor = s_espera.cmd.sensor;
    float x;
    bool ok;
    float banda;
    switch (sensor) {
        case CALIB_SENSOR_TEMP:
            ok = l->temp_ok;
            x = l->temp_cruda_c;
            banda = TEMP_CAL_ESTAB_BANDA_C;
            break;
        case CALIB_SENSOR_PH:
            ok = l->ph_ok && l->temp_ok;
            x = l->v_ph;
            banda = PH_CAL_ESTAB_BANDA_V;
            break;
        case CALIB_SENSOR_TDS:
            ok = l->tds_ok && l->temp_ok;
            x = l->v_tds;
            banda = TDS_CAL_ESTAB_BANDA_V;
            break;
        default:
            ok = l->turb_ok && l->temp_ok;
            x = l->v_turb;
            banda = TURB_CAL_ESTAB_BANDA_V;
            break;
    }
    if (!ok) {
        cal_espera_abortar(CALIB_ERR_LECTURA);
        return;
    }
    cal_ventana_agregar(&s_espera.vent_x, x);
    cal_ventana_agregar(&s_espera.vent_t, l->temp_c);

    bool estable = cal_ventana_estable(&s_espera.vent_x, banda);
    if (sensor == CALIB_SENSOR_PH || sensor == CALIB_SENSOR_TDS) {
        estable = estable && cal_ventana_estable(&s_espera.vent_t, TEMP_CAL_ESTAB_BANDA_C);
    }
    if (estable) {
        cal_espera_terminar();
    } else if (esp_timer_get_time() - s_espera.t_inicio_us > CAL_ESTAB_TIMEOUT_S * US_POR_S) {
        cal_espera_abortar(CALIB_ERR_INESTABLE);
    }
}

/**
 * @brief Vence la sesión abierta a los CAL_SESION_MAX_S del primer punto (no durante una espera suya).
 */
static void cal_sesion_vencimiento(void)
{
    if (!s_sesion.abierta || (s_espera.activa && s_espera.cmd.sensor == s_sesion.sensor)) {
        return;
    }
    if (esp_timer_get_time() - s_sesion.t_inicio_us > CAL_SESION_MAX_S * US_POR_S) {
        ESP_LOGW(TAG, "Sesion de calibracion del sensor %d vencida", s_sesion.sensor);
        s_sesion.abierta = false;
        cal_enviar_estado();
    }
}

/**
 * @brief Controles previos de un punto, antes de responder «esperando».
 */
static calib_error_t cal_punto_validar(const calib_comando_t *cmd)
{
    if (s_espera.activa || (xEventGroupGetBits(g_event_group_sistema) & CALIB_BIT_BAT)) {
        return CALIB_ERR_OCUPADO;
    }
    if (s_sesion.abierta && s_sesion.sensor != cmd->sensor) {
        return (s_sesion.sensor == CALIB_SENSOR_TEMP) ? CALIB_ERR_SESION_TEMP : CALIB_ERR_SESION_PH;
    }
    switch (cmd->sensor) {
        case CALIB_SENSOR_TEMP:
            if (cmd->punto == CALIB_PUNTO_TEMP_ALTO) {
                if (!s_sesion.abierta) {
                    return CALIB_ERR_FALTA_BAJO;
                }
                if (!en_rango(cmd->ref, TEMP_CAL_REF_ALTO_MIN_C, TEMP_CAL_REF_ALTO_MAX_C)) {
                    return CALIB_ERR_REF_RANGO;
                }
            }
            return CALIB_ERR_NINGUNO;
        case CALIB_SENSOR_PH:
            return (ph_indice_punto(cmd->punto) < 0) ? CALIB_ERR_PUNTO_INVALIDO : CALIB_ERR_NINGUNO;
        case CALIB_SENSOR_TDS:
            return en_rango(cmd->ref, TDS_CAL_EC_MIN, TDS_CAL_EC_MAX) ? CALIB_ERR_NINGUNO : CALIB_ERR_REF_RANGO;
        case CALIB_SENSOR_TURB:
            return CALIB_ERR_NINGUNO;
        default:
            return CALIB_ERR_PUNTO_INVALIDO;
    }
}

static void cal_punto_iniciar(const calib_comando_t *cmd)
{
    calib_error_t err = cal_punto_validar(cmd);
    if (err != CALIB_ERR_NINGUNO) {
        cal_enviar_resultado(cmd, err);
        return;
    }
    s_espera = (cal_espera_t){ .activa = true, .cmd = *cmd, .t_inicio_us = esp_timer_get_time() };

    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    ack.esperando = true;
    cal_enviar_ack(&ack, CALIB_ERR_NINGUNO);
}

/**
 * @brief Cancelar y restaurar fábrica: abortan la espera del mismo sensor y descartan su sesión.
 */
static void cal_procesar_comando(const calib_comando_t *cmd)
{
    if (cmd->accion == CALIB_ACCION_PUNTO) {
        cal_punto_iniciar(cmd);
        return;
    }

    if (s_espera.activa && s_espera.cmd.sensor == cmd->sensor) {
        cal_espera_abortar(CALIB_ERR_CANCELADO);
    }
    uint16_t sesion_prev = cal_sesion_huella();
    cal_sesion_descartar(cmd->sensor);

    calib_error_t err = (cmd->accion == CALIB_ACCION_RESTAURAR) ? cal_restaurar(cmd->sensor) : CALIB_ERR_NINGUNO;
    cal_enviar_resultado(cmd, err);
    if (cmd->accion == CALIB_ACCION_RESTAURAR || cal_sesion_huella() != sesion_prev) {
        cal_enviar_estado();
    }
}

/**
 * @brief En ERROR no se calibra: se aborta la espera y se rechazan los comandos pendientes.
 */
static void cal_rechazar_comandos(void)
{
    cal_espera_abortar(CALIB_ERR_SISTEMA);

    calib_comando_t cmd;
    while (xQueueReceive(g_queue_calib_sensor, &cmd, 0) == pdTRUE) {
        cal_enviar_resultado(&cmd, CALIB_ERR_SISTEMA);
    }
}

void sensor_cal_iniciar(void)
{
    cal_nvs_cargar(s_registros, CAL_SENSORES_N);
    cal_enviar_estado();
}

void sensor_cal_ciclo(const sensor_cal_lectura_t *l)
{
    /* En ERROR se sigue midiendo (validez por sensor) pero no se calibra. Antes de los
     * comandos: una espera que empieza en este ciclo toma lecturas desde el próximo. */
    if (xEventGroupGetBits(g_event_group_sistema) & SISTEMA_BIT_ERROR) {
        cal_rechazar_comandos();
    } else {
        cal_espera_actualizar(l);
        calib_comando_t cmd;
        while (xQueueReceive(g_queue_calib_sensor, &cmd, 0) == pdTRUE) {
            cal_procesar_comando(&cmd);
        }
    }
    cal_sesion_vencimiento();
    cal_sincronizar_bits();
}

const cal_temp_t *sensor_cal_temp(void)
{
    return &s_cal_temp;
}

const cal_ph_t *sensor_cal_ph(void)
{
    return &s_cal_ph;
}

const cal_tds_t *sensor_cal_tds(void)
{
    return &s_cal_tds;
}

const cal_turb_t *sensor_cal_turb(void)
{
    return &s_cal_turb;
}
