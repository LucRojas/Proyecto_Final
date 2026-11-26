/**
 * @file drv_oled.h
 * @brief Display OLED 0,96" 128x64 sobre u8g2.
 *
 * Se vende como SSD1306 pero el controlador es un SH1106 (RAM de 132 columnas, visibles
 * 2..129): configurado como SSD1306 la imagen queda corrida 2 px con una columna de ruido.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#ifndef DRV_OLED_H
#define DRV_OLED_H

#include "u8g2.h"

/**
 * @brief Verifica que el display responda, lo inicializa con la GDDRAM limpia y lo enciende.
 * @return Instancia de u8g2 para dibujar, o NULL si el display no responde.
 */
u8g2_t *drv_oled_init(void);

/**
 * @brief Envía el buffer de u8g2 al display.
 */
void drv_oled_update(void);

#endif /* DRV_OLED_H */
