/**
 * @file msg_conexion.h
 * @brief Estado de la conectividad (task_conexion).
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef MSG_CONEXION_H
#define MSG_CONEXION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool conectado;
    bool aprovisionando;
    uint8_t senal; /* 0 a 3, 0 sin conexión */
} msg_conexion_t;

#endif /* MSG_CONEXION_H */
