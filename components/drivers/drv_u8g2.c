/**
 * @file drv_u8g2.c
 * @brief Implementación del HAL de U8G2 para ESP32.
 *
 * Este archivo contiene la inicialización de pines y callbacks
 * necesarios para que la librería U8G2 funcione correctamente
 * sobre ESP32 con I2C o SPI.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "drv_u8g2.h"
#include "drv_i2c.h"

/** Estructura global que mantiene la configuración de pines del display */
static drv_u8g2_t drv_u8g2 = {
    .clk = GPIO_NUM_NC,
    .mosi = GPIO_NUM_NC,
    .sda = GPIO_NUM_NC,
    .cs = GPIO_NUM_NC,
    .reset = GPIO_NUM_NC,
    .dc = GPIO_NUM_NC,
};


void drv_u8g2_init(drv_u8g2_t drv_u8g2_param) {
    drv_u8g2 = drv_u8g2_param;
}

uint8_t u8g2_esp32_i2c_byte_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    static uint8_t buffer[32];
    static uint8_t index = 0;
    static uint8_t i2c_address = 0;

    switch (msg) {
        case U8X8_MSG_BYTE_INIT:
            // I2C ya está inicializado por drv_i2c
            return 1;

        case U8X8_MSG_BYTE_START_TRANSFER:
            i2c_address = u8x8_GetI2CAddress(u8x8) >> 1; // Dirección sin bit R/W
            index = 0;
            return 1;

        case U8X8_MSG_BYTE_SEND:
            if (index + arg_int >= sizeof(buffer)) return 0;
            memcpy(buffer + index, (uint8_t *)arg_ptr, arg_int);
            index += arg_int;
            return 1;

        case U8X8_MSG_BYTE_END_TRANSFER: {
			esp_err_t err = drv_i2c_write(i2c_address, buffer, index);
            return (err == ESP_OK) ? 1 : 0;
        }

        case U8X8_MSG_BYTE_SET_DC:
            return 1;

        default:
            return 0;
    }
}

uint8_t u8g2_esp32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    switch(msg) {
        case U8X8_MSG_GPIO_AND_DELAY_INIT: {
            uint64_t bitmask = 0;
            if (drv_u8g2.dc != GPIO_NUM_NC)    bitmask |= (1ull << drv_u8g2.dc);
            if (drv_u8g2.reset != GPIO_NUM_NC) bitmask |= (1ull << drv_u8g2.reset);
            if (drv_u8g2.cs != GPIO_NUM_NC)    bitmask |= (1ull << drv_u8g2.cs);

            if (bitmask) {
                gpio_config_t gpioConfig = {
                    .pin_bit_mask = bitmask,
                    .mode = GPIO_MODE_OUTPUT,
                    .pull_up_en = GPIO_PULLUP_DISABLE,
                    .pull_down_en = GPIO_PULLDOWN_DISABLE,
                    .intr_type = GPIO_INTR_DISABLE
                };
                gpio_config(&gpioConfig);
            }
            break;
        }

        case U8X8_MSG_GPIO_RESET:
            if (drv_u8g2.reset != GPIO_NUM_NC) {
                gpio_set_level(drv_u8g2.reset, arg_int);
            }
            break;

        case U8X8_MSG_GPIO_CS:
            if (drv_u8g2.cs != GPIO_NUM_NC) {
                gpio_set_level(drv_u8g2.cs, arg_int);
            }
            break;

        case U8X8_MSG_GPIO_I2C_CLOCK:
            if (drv_u8g2.clk != GPIO_NUM_NC) {
                gpio_set_level(drv_u8g2.clk, arg_int);
            }
            break;

        case U8X8_MSG_GPIO_I2C_DATA:
            if (drv_u8g2.sda != GPIO_NUM_NC) {
                gpio_set_level(drv_u8g2.sda, arg_int);
            }
            break;

        case U8X8_MSG_DELAY_MILLI:
            /* Redondeo hacia arriba + 1 tick: garantiza al menos arg_int ms con tick de 10 ms. */
            vTaskDelay((arg_int + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS + 1);
            break;
    }

    return 0;
}