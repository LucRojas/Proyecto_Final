/**
 * @file drv_oled.h
 * @brief Driver del display OLED 128x64 (controlador SH1106) sobre U8G2 e I2C.
 *
 * El módulo se comercializa como SSD1306, pero el controlador es compatible SH1106
 * (RAM de 132 columnas, visibles 2..129): con la configuración de SSD1306 la imagen
 * queda corrida 2 px y aparece una columna de ruido.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#ifndef DRV_OLED_H
#define DRV_OLED_H
// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include "u8g2.h"

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Verifica que el display responda, lo inicializa con la GDDRAM limpia y lo enciende.
 *
 * @return u8g2_t* Puntero a la estructura U8G2 inicializada, o NULL si el display no responde.
 */
u8g2_t* drv_oled_iniciar(void);

/**
 * @brief Envía el contenido del buffer al display.
 */
void drv_oled_actualizar(void);

#endif /* DRV_OLED_H */
