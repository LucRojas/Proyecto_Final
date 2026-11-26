/**
 * @file drv_ds18b20.h
 * @brief Sensor de temperatura DS18B20 sobre drv_onewire.
 *
 * Un solo sensor en el bus: se direcciona con Skip ROM.
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#ifndef DRV_DS18B20_H
#define DRV_DS18B20_H

#include <stdint.h>
#include "esp_err.h"

/**
 * @brief Verifica la presencia del sensor y configura la resolución (9 a 12 bits).
 * @return ESP_ERR_NOT_FOUND si el sensor no responde.
 */
esp_err_t drv_ds18b20_init(uint8_t resolution);

/**
 * @brief Dispara una conversión, espera su tiempo según la resolución (800 ms a 12 bits, con
 *        la CPU libre para dormir) y lee la temperatura (°C).
 */
esp_err_t drv_ds18b20_read_temperature(float *temperature);

#endif /* DRV_DS18B20_H */
