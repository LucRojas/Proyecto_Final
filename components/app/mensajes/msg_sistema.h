/**
 * @file msg_sistema.h
 * @brief Mensaje de task_sistema: estado del sistema y fallas de hardware activas.
 */

#ifndef MSG_SISTEMA_H
#define MSG_SISTEMA_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estados posibles de la máquina de estados principal (task_sistema).
 */
typedef enum {
    SISTEMA_ACTIVO = 0,
    SISTEMA_BAT_BAJA,
    SISTEMA_ERROR,
} sistema_estado_t;

typedef struct {
    sistema_estado_t estado;
    bool alim_externa;
    bool falla_adc;      /* ADS1115 sin respuesta: sin pH, TDS, turbidez ni batería (causa ERROR) */
    bool falla_ds18b20;  /* sin temperatura: se compensa a 25 °C */
    bool falla_display;
} msg_sistema_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_SISTEMA_H */
