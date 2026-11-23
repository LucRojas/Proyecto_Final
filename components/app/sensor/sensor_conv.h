/**
 * @file sensor_conv.h
 * @brief Modelos de conversión de cada sensor: tensión (o lectura cruda) a magnitud física.
 *
 * Funciones puras: reciben la medición, la temperatura de compensación y las constantes de
 * calibración, y devuelven la magnitud. No dependen de FreeRTOS ni del estado de la tarea.
 */

#ifndef SENSOR_CONV_H
#define SENSOR_CONV_H

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_TEMP_REF_C     25.0f    /* temperatura de referencia de las compensaciones */
#define KELVIN_OFFSET         273.15f

/* pH (PH-4502C, trimpot de offset en 1,65 V con el BNC en cortocircuito) */
#define PH_V7_FABRICA         1.65f
#define PH_PENDIENTE_FABRICA      (-0.177f) /* V/pH a 25 °C: sin calibrar y referencia del % */

/* TDS (DFRobot SEN0244, librería GravityTDS) */
#define TDS_COEF_TEMP         0.02f /* 2 %/°C */
#define TDS_V_SATURACION      2.25f /* salida del módulo saturada (V) */

/* Turbidez (DFRobot SEN0189 a 5 V): salida del módulo con agua limpia (0 NTU) */
#define TURB_V_LIMPIA_NOMINAL  4.2f

/**
 * @brief Temperatura corregida: T = a * T_raw + b.
 */
float sensor_conv_temperatura(float t_cruda_c, float ganancia, float offset_c);

/**
 * @brief pH por tramos (ácido: V >= V7, básico: V < V7). Las pendientes están a 25 °C y se
 *        escalan con la temperatura absoluta (Nernst), con el punto isopotencial en pH 7.
 */
float sensor_conv_ph(float v, float temp_c, float v7, float pendiente_acida_25, float pendiente_basica_25);

/**
 * @brief Polinomio de GravityTDS: EC (uS/cm) sin compensar y con K = 1.
 */
float sensor_conv_tds_pol(float v);

/**
 * @brief TDS (ppm): EC = poly(V) * K, llevada a 25 °C (2 %/°C) y por el factor TDS/EC.
 */
float sensor_conv_tds(float v, float temp_c, float k);

/**
 * @brief Turbidez (NTU) con la curva de DFRobot, desplazada según la tensión medida con agua limpia.
 * @param v_sensor Tensión en la salida del módulo (antes del divisor).
 */
float sensor_conv_ntu(float v_sensor, float v_limpia);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_CONV_H */
