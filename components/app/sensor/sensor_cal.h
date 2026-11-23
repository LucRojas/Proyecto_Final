/**
 * @file sensor_cal.h
 * @brief Calibración de temperatura, pH, TDS y turbidez (la de batería está en task_alim).
 *
 * task_sensor la alimenta una vez por ciclo con la lectura filtrada; el módulo atiende los
 * comandos de g_queue_calib_sensor, responde por g_queue_calib_ack y publica sus constantes por
 * g_queue_calib_estado_sensor.
 */

#ifndef SENSOR_CAL_H
#define SENSOR_CAL_H

#include <stdbool.h>
#include "msg_calib.h"

#ifdef __cplusplus
extern "C" {
#endif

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
 * @brief Lectura del ciclo que alimenta la espera de estabilidad.
 */
typedef struct {
    bool temp_ok;
    float temp_cruda_c; /* DS18B20 sin corregir */
    float temp_c;     /* corregida: temperatura de la solución */
    bool ph_ok;
    float v_ph;       /* tensiones filtradas (V) */
    bool tds_ok;
    float v_tds;
    bool turb_ok;
    float v_turb;     /* en la salida del módulo (antes del divisor) */
} sensor_cal_lectura_t;

/**
 * @brief Carga los registros de la NVS (o valores de fábrica) y publica el estado.
 */
void sensor_cal_iniciar(void);

/**
 * @brief Avanza la calibración un ciclo: espera de estabilidad, comandos pendientes,
 *        vencimiento de la sesión y bits de calibración en curso del event group.
 *        En ERROR rechaza los comandos. Llamar antes de convertir: una calibración
 *        nueva se aplica en el mismo ciclo.
 */
void sensor_cal_ciclo(const sensor_cal_lectura_t *lectura);

/* Constantes vigentes (calibradas o de fábrica). */
const cal_temp_t *sensor_cal_temp(void);
const cal_ph_t *sensor_cal_ph(void);
const cal_tds_t *sensor_cal_tds(void);
const cal_turb_t *sensor_cal_turb(void);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_CAL_H */
