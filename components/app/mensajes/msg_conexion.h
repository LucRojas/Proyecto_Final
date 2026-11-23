/**
 * @file msg_conexion.h
 * @brief Mensaje de task_conexion: estado de la conectividad WiFi.
 */

#ifndef MSG_CONEXION_H
#define MSG_CONEXION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_conexion con el estado de conectividad WiFi.
 */
typedef struct {
    bool conectado;
    bool aprovisionando;
    uint8_t senal; /* nivel de señal 0..3 (0 sin conexión) */
} msg_conexion_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_CONEXION_H */
