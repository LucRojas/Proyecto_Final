/**
 * @file app_display.c
 * @brief Implementación de la capa de aplicación para el display SSD1306.
 *
 * Contiene funciones de alto nivel para mostrar mensajes y datos
 * en el OLED, utilizando el driver drv_ssd1306.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#include "freertos/FreeRTOS.h"
#include "app_display.h"
#include "drv_ssd1306.h"
#include "u8g2.h"
#include <stdio.h>

static u8g2_t *u8g2;  /**< Puntero a la instancia U8G2 del driver. */

void app_display_init(void)
{
    u8g2 = drv_ssd1306_init();
}

void app_display_welcome(void)
{
    drv_ssd1306_clear();

    u8g2_SetFont(u8g2, u8g2_font_ncenB08_tr);
    u8g2_DrawStr(u8g2, 10, 20, "Proyecto ESP32");
    u8g2_DrawStr(u8g2, 10, 40, "Display OK");

    drv_ssd1306_update();
}

void app_display_show_value(const char *label, int value)
{
    char buffer[32];
    snprintf(buffer, sizeof(buffer), "%s: %d", label, value);

    drv_ssd1306_clear();
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(u8g2, 5, 20, buffer);
    drv_ssd1306_update();
}

void app_display_show_sensors(const sensor_data_t *data)
{
    char line1[32];
    char line2[32];
    char line3[32];
    char line4[32];

    snprintf(line1, sizeof(line1), "Temp: %.2f C", data->temperatura_c);
    snprintf(line2, sizeof(line2), "pH:   %.2f", data->ph);
    snprintf(line3, sizeof(line3), "TDS:  %.2f V", data->tds_ppm);
    snprintf(line4, sizeof(line4), "Turb: %.2f V", data->turbidez_ntu);

    drv_ssd1306_clear();
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(u8g2, 5, 12, line1);
    u8g2_DrawStr(u8g2, 5, 28, line2);
    u8g2_DrawStr(u8g2, 5, 44, line3);
    u8g2_DrawStr(u8g2, 5, 60, line4);
    drv_ssd1306_update();
}

void task_app_display_init(void* pvParameters){
    app_display_init();
    app_display_welcome();
    vTaskDelete(NULL);
}
