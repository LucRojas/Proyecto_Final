/**
 * @file msg_sensor.h
 * @brief Mensaje de task_sensor: última medición de todos los sensores.
 */

#ifndef MSG_SENSOR_H
#define MSG_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_sensor con la última medición de todos los sensores.
 */
typedef struct {
    float temperatura_c; /* corregida con la calibración */
    float ph;
    float tds_ppm;
    float turbidez_ntu;
    float temp_cruda_c;    /* DS18B20 sin corregir */
    float v_ph;          /* tensiones filtradas (V) */
    float v_tds;
    float v_turb;        /* en la salida del módulo (antes del divisor) */
    bool tds_saturado;   /* salida del módulo de TDS saturada: tds_ppm es un mínimo */
    bool valida_temp;
    bool valida_ph;
    bool valida_tds;
    bool valida_ntu;
    bool valida; /* AND de los valid_* */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} msg_sensor_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_SENSOR_H */
