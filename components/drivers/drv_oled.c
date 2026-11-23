/**
 * @file drv_oled.c
 * @brief Implementación del driver del display OLED (SH1106) sobre U8G2.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#include "drv_oled.h"
#include "drv_i2c.h"
#include "drv_u8g2.h"
#include "hardware.h"
#include "esp_log.h"

static const char *TAG = "DRV_OLED";
static u8g2_t s_u8g2;  /**< Instancia de U8G2 del display. */

u8g2_t* drv_oled_init(void)
{
    ESP_LOGI(TAG, "Inicializando display...");

    // u8g2 no informa los errores de bus: sin esta verificación el display ausente pasa inadvertido
    if (drv_i2c_probe(HW_I2C_ADDR_OLED) != ESP_OK) {
        ESP_LOGE(TAG, "El display no responde en 0x%02X", HW_I2C_ADDR_OLED);
        return NULL;
    }

    u8g2_Setup_sh1106_i2c_128x64_noname_f(
        &s_u8g2,
        U8G2_R0,
        drv_u8g2_cb_i2c,
        drv_u8g2_cb_delay
    );
    u8x8_SetI2CAddress(u8g2_GetU8x8(&s_u8g2), HW_I2C_ADDR_OLED << 1);  // u8g2 usa la notación de 8 bits

    u8g2_InitDisplay(&s_u8g2);
    // Se limpia la GDDRAM antes de encender el panel para no mostrar la imagen previa al apagado
    u8g2_ClearBuffer(&s_u8g2);
    u8g2_SendBuffer(&s_u8g2);
    u8g2_SetPowerSave(&s_u8g2, 0); // Display ON

    ESP_LOGI(TAG, "Display inicializado");
    return &s_u8g2;
}

void drv_oled_update(void)
{
    u8g2_SendBuffer(&s_u8g2);
}
