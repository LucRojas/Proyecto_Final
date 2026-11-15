/**
 * @file drv_ssd1306.c
 * @brief Implementación del driver de bajo nivel para el display SSD1306.
 *
 * Este archivo implementa las funciones de inicialización y control
 * básicas para el OLED SSD1306, utilizando la librería U8G2.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#include "drv_ssd1306.h"
#include "drv_i2c.h"
#include "esp_log.h"
#include "drv_u8g2.h"

static const char *TAG = "DRV_SSD1306";
static u8g2_t u8g2;  /**< Instancia global de U8G2 para el display SSD1306. */

u8g2_t* drv_ssd1306_init(void)
{
    ESP_LOGI(TAG, "Inicializando SSD1306...");

    // El módulo usa un controlador compatible SH1106 (RAM de 132 columnas, visibles 2..129)
    u8g2_Setup_sh1106_i2c_128x64_noname_f(
        &u8g2,
        U8G2_R0,
        u8g2_esp32_i2c_byte_cb,
        u8g2_esp32_gpio_and_delay_cb
    );

    u8g2_InitDisplay(&u8g2);
    // Se limpia la GDDRAM antes de encender el panel para no mostrar la imagen previa al apagado
    u8g2_ClearBuffer(&u8g2);
    u8g2_SendBuffer(&u8g2);
    u8g2_SetPowerSave(&u8g2, 0); // Display ON

    ESP_LOGI(TAG, "SSD1306 inicializado correctamente.");
    return &u8g2;
}

void drv_ssd1306_clear(void)
{
    u8g2_ClearBuffer(&u8g2);
    u8g2_SendBuffer(&u8g2);
}

void drv_ssd1306_update(void)
{
    u8g2_SendBuffer(&u8g2);
}

u8g2_t* drv_ssd1306_get_u8g2(void)
{
    return &u8g2;
}
