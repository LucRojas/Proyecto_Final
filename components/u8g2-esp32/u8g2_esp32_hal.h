/*
 * u8g2_esp32_hal.h
 *
 *  Created on: Feb 12, 2017
 *      Author: kolban
 */

#ifndef U8G2_ESP32_HAL_H_
#define U8G2_ESP32_HAL_H_
#include "u8g2.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"

/**
 * @brief Pines y configuración para el HAL de U8G2.
 */
typedef struct {
    gpio_num_t clk;     ///< Pin SPI/I2C CLK
    gpio_num_t mosi;    ///< Pin SPI MOSI
    gpio_num_t sda;     ///< Pin I2C SDA
    gpio_num_t cs;      ///< Pin SPI CS
    gpio_num_t reset;   ///< Pin RESET del display
    gpio_num_t dc;      ///< Pin DC (SPI)
} u8g2_esp32_hal_t;

/**
 * @brief Inicializa la estructura HAL con los pines definidos.
 * 
 * @param u8g2_esp32_hal_param Estructura con la configuración de pines.
 */
void u8g2_esp32_hal_init(u8g2_esp32_hal_t u8g2_esp32_hal_param);

/**
 * @brief Callback para transferencias por I2C.
 */
uint8_t u8g2_esp32_i2c_byte_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

/**
 * @brief Callback para manejo de GPIOs y delays.
 */
uint8_t u8g2_esp32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

#endif /* U8G2_ESP32_HAL_H_ */
