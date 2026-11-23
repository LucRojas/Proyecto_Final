/**
 * @file drv_ssd1306.h
 * @brief Driver de bajo nivel para el display SSD1306 utilizando U8G2 con I2C.
 *
 * Este módulo inicializa y gestiona el display OLED SSD1306
 * a través de la librería U8G2 y el bus I2C configurado en el ESP32.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#ifndef DRV_SSD1306_H
#define DRV_SSD1306_H
// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include "u8g2.h"

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicializa el display SSD1306.
 *
 * @return u8g2_t* Puntero a la estructura U8G2 inicializada, o NULL si el display no responde.
 */
u8g2_t* drv_ssd1306_init(void);

/**
 * @brief Envía el contenido del buffer al display.
 */
void drv_ssd1306_update(void);

#endif /* DRV_SSD1306_H */
