/**
 * @file msg_alim.h
 * @brief Mensaje de task_alim: estado de la alimentación.
 */

#ifndef MSG_ALIM_H
#define MSG_ALIM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_alim con el estado de la alimentación.
 */
typedef struct {
    float tension_bat_v;
    uint8_t porcentaje_bat;
    bool alim_externa;
    bool bat_presente; /* tensión dentro del rango de una celda: hay batería conectada */
    bool valida;   /* lectura del ADC exitosa */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} msg_alim_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_ALIM_H */
