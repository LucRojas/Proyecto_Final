/**
 * @file msg_sensor.h
 * @brief Última medición de todos los sensores (task_sensor).
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef MSG_SENSOR_H
#define MSG_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float temperatura_c; /* corregida con la calibración */
    float ph;
    float tds_ppm;
    float turbidez_ntu;
    float temp_cruda_c; /* DS18B20 sin corregir */
    float v_ph;         /* tensiones filtradas */
    float v_tds;
    float v_turb;      /* en la salida del módulo, antes del divisor */
    bool tds_saturado; /* el módulo de TDS saturó: tds_ppm es un mínimo */
    bool valida_temp;
    bool valida_ph;
    bool valida_tds;
    bool valida_ntu;
    bool valida;  /* todas las anteriores */
    int64_t t_us; /* instante de la medición (esp_timer) */
} msg_sensor_t;

#endif /* MSG_SENSOR_H */
