/**
 * @file drv_u8g2.h
 * @brief HAL para displays U8G2 en ESP32.
 *
 * Este módulo define la capa de abstracción de hardware (HAL) necesaria
 * para usar la librería U8G2 con ESP32 mediante I2C o SPI. Contiene
 * estructuras de configuración de pines y callbacks requeridos por U8G2.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#ifndef DRV_U8G2_H_
#define DRV_U8G2_H_

// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include "u8g2.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"

// --------------------------------------------------------------------------
// Definiciones
// --------------------------------------------------------------------------
/**
 * @brief Estructura de configuración de pines para U8G2 HAL.
 */
typedef struct {
    gpio_num_t clk;     /**< Pin SPI/I2C CLK */
    gpio_num_t mosi;    /**< Pin SPI MOSI */
    gpio_num_t sda;     /**< Pin I2C SDA */
    gpio_num_t cs;      /**< Pin SPI CS */
    gpio_num_t reset;   /**< Pin RESET del display */
    gpio_num_t dc;      /**< Pin DC (SPI) */
} drv_u8g2_t;

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicializa la configuración de pines del HAL de U8G2.
 *
 * Debe llamarse antes de usar cualquier función que interactúe con U8G2.
 *
 * @param drv_u8g2_param Estructura con los pines configurados para el display.
 */
void drv_u8g2_init(drv_u8g2_t drv_u8g2_param);

/**
 * @brief Callback de U8G2 para transferencias por I2C.
 *
 * Esta función es llamada internamente por U8G2 durante operaciones I2C.
 *
 * @param u8x8 Puntero a la estructura u8x8_t de U8G2.
 * @param msg Mensaje enviado por la librería U8G2.
 * @param arg_int Argumento entero asociado al mensaje.
 * @param arg_ptr Puntero a datos asociados al mensaje.
 * @return 1 si la operación fue exitosa, 0 si ocurrió un error.
 */
uint8_t u8g2_esp32_i2c_byte_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

/**
 * @brief Callback de U8G2 para manejar GPIOs y delays.
 *
 * Esta función permite que U8G2 controle pines (RESET, CS, DC) y genere
 * retardos en milisegundos.
 *
 * @param u8x8 Puntero a la estructura u8x8_t de U8G2.
 * @param msg Mensaje enviado por la librería U8G2.
 * @param arg_int Argumento entero asociado al mensaje.
 * @param arg_ptr Puntero a datos asociados al mensaje.
 * @return 0 (este callback no retorna errores críticos).
 */
uint8_t u8g2_esp32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

#endif /* DRV_U8G2_H_ */
