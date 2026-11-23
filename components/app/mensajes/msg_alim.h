/**
 * @file msg_alim.h
 * @brief Estado de la alimentación (task_alim).
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef MSG_ALIM_H
#define MSG_ALIM_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float tension_bat_v;
    uint8_t porcentaje_bat;
    bool alim_externa;
    bool bat_presente; /* tensión dentro del rango de una celda */
    bool valida;       /* lectura del ADC exitosa */
    int64_t t_us;      /* instante de la medición (esp_timer) */
} msg_alim_t;

#endif /* MSG_ALIM_H */
