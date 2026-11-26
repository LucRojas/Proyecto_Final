/**
 * @file drv_onewire.h
 * @brief Bus 1-Wire maestro por GPIO (velocidad estándar).
 *
 * Los slots se generan con retardos activos y secciones críticas de a un bit (70 us como
 * máximo). Un solo usuario: no es reentrante.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef DRV_ONEWIRE_H
#define DRV_ONEWIRE_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define ONEWIRE_CMD_SKIP_ROM 0xCC

/**
 * @brief Configura el pin como drenador abierto (el pull-up es externo).
 */
esp_err_t drv_onewire_init(void);

/**
 * @brief Abre y cierra una transacción: mientras está abierta la CPU queda a frecuencia máxima
 *        y sin light-sleep, que alterarían los tiempos de los slots.
 */
void drv_onewire_begin(void);
void drv_onewire_end(void);

/**
 * @return ESP_ERR_NOT_FOUND sin pulso de presencia; ESP_ERR_INVALID_STATE si la línea está en
 *         bajo antes del reset (bus en cortocircuito).
 */
esp_err_t drv_onewire_reset(void);

void drv_onewire_write_byte(uint8_t byte);
uint8_t drv_onewire_read_byte(void);

/**
 * @brief CRC-8 de Maxim (X^8 + X^5 + X^4 + 1).
 */
uint8_t drv_onewire_crc8(const uint8_t *data, size_t len);

#endif /* DRV_ONEWIRE_H */
