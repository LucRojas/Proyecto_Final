/**
 * @file srv_dns.h
 * @brief DNS del portal cautivo: responde a toda consulta tipo A con la IP del AP.
 *
 * Es lo que hace que el celular detecte el portal y lo abra solo.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef SRV_DNS_H
#define SRV_DNS_H

#include <stdint.h>
#include "esp_err.h"

/**
 * @param ip IP del AP en orden de red.
 * @return ESP_ERR_INVALID_STATE si ya estaba activo.
 */
esp_err_t srv_dns_iniciar(uint32_t ip);

/**
 * @brief Bloquea hasta ~0,2 s mientras la tarea termina su espera de recepción.
 */
void srv_dns_detener(void);

#endif /* SRV_DNS_H */
