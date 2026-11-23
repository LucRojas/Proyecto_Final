/**
 * @file sensor_cal.h
 * @brief Calibración de temperatura, pH, TDS y turbidez (la de batería está en task_alim).
 *
 * task_sensor le pasa la lectura filtrada en cada ciclo. Los comandos llegan por
 * g_queue_calib_sensor, las respuestas salen por g_queue_calib_ack y las constantes por
 * g_queue_calib_estado_sensor.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef SENSOR_CAL_H
#define SENSOR_CAL_H

#include <stdbool.h>
#include "msg_calib.h"

/* Registros NVS: primero las constantes que se usan para medir, después las mediciones de las que
 * salieron (quedan como registro de la calibración). */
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

typedef struct {
    bool temp_ok;
    float temp_cruda_c;
    float temp_c; /* temperatura de la solución, corregida */
    bool ph_ok;
    float v_ph;
    bool tds_ok;
    float v_tds;
    bool turb_ok;
    float v_turb; /* en la salida del módulo */
} sensor_cal_lectura_t;

/**
 * @brief Carga los registros (o valores de fábrica) y publica el estado.
 */
void sensor_cal_iniciar(void);

/**
 * @brief Avanza un ciclo: espera de estabilidad, comandos pendientes, vencimiento de la sesión
 *        y bits CALIB_BIT_*. En ERROR rechaza los comandos.
 * @note Llamar antes de convertir, así una calibración nueva se aplica en el mismo ciclo.
 */
void sensor_cal_ciclo(const sensor_cal_lectura_t *lectura);

/* Constantes vigentes, calibradas o de fábrica. */
const cal_temp_t *sensor_cal_temp(void);
const cal_ph_t *sensor_cal_ph(void);
const cal_tds_t *sensor_cal_tds(void);
const cal_turb_t *sensor_cal_turb(void);

#endif /* SENSOR_CAL_H */
