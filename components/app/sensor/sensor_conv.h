/**
 * @file sensor_conv.h
 * @brief Modelos de conversión de cada sensor a su magnitud física.
 *
 * Funciones puras: reciben la medición, la temperatura de compensación y las constantes de
 * calibración.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef SENSOR_CONV_H
#define SENSOR_CONV_H

#define SENSOR_TEMP_REF_C 25.0f
#define KELVIN_OFFSET     273.15f

/* PH-4502C con divisor 10k/22k (k = 0,6875):  offset con el BNC en cortocircuito, ~1,70 V en AIN1. */
#define PH_V7_FABRICA        1.70f
#define PH_PENDIENTE_FABRICA (-0.1217f) /* V/pH a 25 °C (-0,177 * k); también es la referencia del % */

/* SEN0244 (librería GravityTDS) */
#define TDS_COEF_TEMP    0.02f /* 2 %/°C */
#define TDS_V_SATURACION 2.25f

/* SEN0189 a 5 V: salida con agua limpia (0 NTU) */
#define TURB_V_LIMPIA_NOMINAL 4.2f

float sensor_conv_temperatura(float t_cruda_c, float ganancia, float offset_c);

/**
 * @brief pH por tramos (ácido V >= V7, básico V < V7). Las pendientes están a 25 °C y se
 *        escalan con la temperatura absoluta (Nernst); punto isopotencial en pH 7.
 */
float sensor_conv_ph(float v, float temp_c, float v7, float pendiente_acida_25, float pendiente_basica_25);

/**
 * @brief Polinomio de GravityTDS: EC (uS/cm) sin compensar, con K = 1.
 */
float sensor_conv_tds_pol(float v);

/**
 * @brief TDS (ppm) = pol(V) * K, llevada a 25 °C y por el factor TDS/EC.
 */
float sensor_conv_tds(float v, float temp_c, float k);

/**
 * @brief Curva de DFRobot desplazada según la tensión medida con agua limpia.
 * @param v_sensor Tensión en la salida del módulo (antes del divisor).
 */
float sensor_conv_ntu(float v_sensor, float v_limpia);

#endif /* SENSOR_CONV_H */
