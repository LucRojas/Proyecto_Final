/**
 * @file msg_power.h
 * @brief Mensaje de task_power: estado de la alimentación.
 */

#ifndef MSG_POWER_H
#define MSG_POWER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_power con el estado de la alimentación.
 */
typedef struct {
    float battery_voltage;
    uint8_t battery_percent;
    bool charging;
    bool present; /* tensión dentro del rango de una celda: hay batería conectada */
    bool valid;   /* lectura del ADC exitosa */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} power_event_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_POWER_H */
