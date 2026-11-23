/**
 * @file msg_sistema.h
 * @brief Mensaje de task_system: estado del sistema y fallas de hardware activas.
 */

#ifndef MSG_SISTEMA_H
#define MSG_SISTEMA_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estados posibles de la máquina de estados principal (task_system).
 */
typedef enum {
    SYSTEM_STATE_ACTIVO = 0,
    SYSTEM_STATE_BAT_BAJA,
    SYSTEM_STATE_ERROR,
} system_state_t;

typedef struct {
    system_state_t estado;
    bool alimentacion_externa;
    bool falla_adc;      /* ADS1115 sin respuesta: sin pH, TDS, turbidez ni batería (causa ERROR) */
    bool falla_ds18b20;  /* sin temperatura: se compensa a 25 °C */
    bool falla_display;
} msg_sistema_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_SISTEMA_H */
