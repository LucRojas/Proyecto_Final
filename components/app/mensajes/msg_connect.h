/**
 * @file msg_connect.h
 * @brief Mensaje de task_connect: estado de la conectividad WiFi.
 */

#ifndef MSG_CONNECT_H
#define MSG_CONNECT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_connect con el estado de conectividad WiFi.
 */
typedef struct {
    bool conectado;
    bool aprovisionando;
    uint8_t senal; /* nivel de señal 0..3 (0 sin conexión) */
} connect_event_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_CONNECT_H */
