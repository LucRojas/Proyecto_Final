/**
 * @file drv_u8g2.h
 * @brief HAL de U8G2 para ESP32 sobre drv_i2c.
 *
 * Callbacks que U8G2 necesita para transferir bytes por I2C y generar retardos.
 * El display no usa pines de control (RESET, CS, DC): solo SDA/SCL del bus compartido.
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

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Callback de U8G2 para transferencias por I2C.
 *
 * Acumula los bytes de una transferencia y los envía en una sola escritura de drv_i2c.
 *
 * @param u8x8 Puntero a la estructura u8x8_t de U8G2.
 * @param msg Mensaje enviado por la librería U8G2.
 * @param arg_int Argumento entero asociado al mensaje.
 * @param arg_ptr Puntero a datos asociados al mensaje.
 * @return 1 si la operación fue exitosa, 0 si ocurrió un error.
 */
uint8_t u8g2_esp32_i2c_byte_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

/**
 * @brief Callback de U8G2 para retardos (no hay GPIO de control que manejar).
 *
 * @param u8x8 Puntero a la estructura u8x8_t de U8G2.
 * @param msg Mensaje enviado por la librería U8G2.
 * @param arg_int Argumento entero asociado al mensaje.
 * @param arg_ptr Puntero a datos asociados al mensaje.
 * @return 1 si el mensaje se atendió, 0 si no corresponde.
 */
uint8_t u8g2_esp32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

#endif /* DRV_U8G2_H_ */
