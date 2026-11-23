/**
 * @file drv_ds18b20.h
 * @brief Sensor de temperatura DS18B20 sobre el componente espressif/ds18b20 (OneWire por RMT).
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#ifndef DRV_DS18B20_H
#define DRV_DS18B20_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"

typedef struct {
    gpio_num_t gpio_pin;
    uint32_t resolution; /* 9 a 12 bits */
} drv_ds18b20_config_t;

typedef void *drv_ds18b20_handle_t;

/**
 * @brief Inicializa el bus OneWire y toma el primer DS18B20 que encuentra.
 * @return ESP_ERR_NOT_FOUND si no hay ningún DS18B20 en el bus.
 */
esp_err_t drv_ds18b20_init(const drv_ds18b20_config_t *config, drv_ds18b20_handle_t *handle);

/**
 * @brief Dispara una conversión, espera su tiempo según la resolución y lee la temperatura (°C).
 *        Bloquea hasta 800 ms a 12 bits.
 */
esp_err_t drv_ds18b20_read_temperature(drv_ds18b20_handle_t handle, float *temperature);

#endif /* DRV_DS18B20_H */
