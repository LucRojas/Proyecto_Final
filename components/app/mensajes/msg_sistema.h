/**
 * @file msg_sistema.h
 * @brief Estado del sistema y fallas de hardware (task_sistema).
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef MSG_SISTEMA_H
#define MSG_SISTEMA_H

#include <stdbool.h>

typedef enum {
    SISTEMA_ACTIVO = 0,
    SISTEMA_BAT_BAJA,
    SISTEMA_ERROR,
} sistema_estado_t;

typedef struct {
    sistema_estado_t estado;
    bool alim_externa;
    bool falla_adc;     /* sin pH, TDS, turbidez ni batería: causa ERROR */
    bool falla_ds18b20; /* se compensa a 25 °C */
    bool falla_display;
} msg_sistema_t;

#endif /* MSG_SISTEMA_H */
