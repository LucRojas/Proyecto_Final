/**
 * @file drv_oled.c
 * @brief Display OLED (SH1106) sobre u8g2.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#include "drv_oled.h"
#include "drv_i2c.h"
#include "drv_u8g2.h"
#include "hardware.h"
#include "esp_log.h"

static const char *TAG = "DRV_OLED";

static u8g2_t s_u8g2;

u8g2_t *drv_oled_init(void)
{
    /* u8g2 no informa errores de bus: sin esto, un display ausente pasa inadvertido. */
    if (drv_i2c_probe(HW_I2C_ADDR_OLED) != ESP_OK) {
        ESP_LOGE(TAG, "El display no responde en 0x%02X", HW_I2C_ADDR_OLED);
        return NULL;
    }

    u8g2_Setup_sh1106_i2c_128x64_noname_f(&s_u8g2, U8G2_R0, drv_u8g2_cb_i2c, drv_u8g2_cb_delay);
    u8x8_SetI2CAddress(u8g2_GetU8x8(&s_u8g2), HW_I2C_ADDR_OLED << 1); /* u8g2 usa la dirección de 8 bits */
    u8g2_InitDisplay(&s_u8g2);

    /* La GDDRAM sobrevive a un apagado corto: se limpia antes de encender el panel. */
    u8g2_ClearBuffer(&s_u8g2);
    u8g2_SendBuffer(&s_u8g2);
    u8g2_SetPowerSave(&s_u8g2, 0);

    ESP_LOGI(TAG, "Display inicializado");
    return &s_u8g2;
}

void drv_oled_update(void)
{
    u8g2_SendBuffer(&s_u8g2);
}
