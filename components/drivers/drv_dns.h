/**
 * @file drv_dns.h
 * @brief Servidor DNS mínimo para el portal cautivo de aprovisionamiento.
 *
 * Responde a toda consulta tipo A con la IP del Access Point, de modo que
 * el sistema operativo del celular detecte el portal cautivo y lo abra solo.
 *
 * @author Luciano Rojas
 * @date 2026-11-09
 */

#pragma once

#ifndef DRV_DNS_H
#define DRV_DNS_H

// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicia la tarea del servidor DNS en el puerto UDP 53.
 *
 * @param ip_addr IP (en orden de red) con la que se responde a toda consulta.
 * @return ESP_OK si la tarea se creó, ESP_ERR_INVALID_STATE si ya estaba activa.
 */
esp_err_t drv_dns_start(uint32_t ip_addr);

/**
 * @brief Detiene la tarea del servidor DNS y libera el puerto.
 *
 * Bloquea hasta ~0,2 s mientras la tarea termina su espera de recepción.
 */
void drv_dns_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* DRV_DNS_H */
