/**
 * @file drv_i2c.h
 * @brief Bus I2C maestro compartido por el ADS1115 y el display.
 *
 * Las transacciones se serializan con un mutex propio: se puede usar desde cualquier tarea.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#ifndef DRV_I2C_H
#define DRV_I2C_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t drv_i2c_init(void);

/**
 * @brief Escribe len bytes en el dispositivo addr (dirección de 7 bits).
 */
esp_err_t drv_i2c_write(uint8_t addr, const uint8_t *data, size_t len);

/**
 * @brief Escribe el número de registro y lee len bytes en la misma transacción.
 */
esp_err_t drv_i2c_write_read(uint8_t addr, uint8_t reg, uint8_t *data, size_t len);

/**
 * @brief Verifica que haya un dispositivo en addr.
 * @return ESP_OK si respondió con ACK.
 */
esp_err_t drv_i2c_probe(uint8_t addr);

#endif /* DRV_I2C_H */
