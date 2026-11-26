/**
 * @file drv_u8g2.h
 * @brief Callbacks de u8g2 sobre drv_i2c.
 *
 * El display no tiene pines de control (RESET, CS, DC): solo usa el bus I2C compartido.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#ifndef DRV_U8G2_H
#define DRV_U8G2_H

#include "u8g2.h"

/**
 * @brief Junta los bytes de una transferencia de u8g2 y los envía en una sola escritura I2C.
 */
uint8_t drv_u8g2_cb_i2c(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

/**
 * @brief Retardos que pide u8g2 (no hay GPIO de control).
 */
uint8_t drv_u8g2_cb_delay(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

#endif /* DRV_U8G2_H */
