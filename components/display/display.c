/************************************************************************************************
 * @file adc.c
 * @brief Implementación del módulo Display.
 *
 * Este archivo contiene la implementación de las funciones declaradas en `display.h`
 * para la configuración y manejo de una pantalla OLED en un microcontrolador ESP32.
 * Incluye la inicialización de la pantalla SSD1603.
 * 
 * @author Luciano Rojas
 * @date 19/02/2025
 * @version V1.00
 ************************************************************************************************/
#include "display.h"

// Objeto del display
u8g2_t u8g2;
// Configurar los parámetros del display
display_parameters_t display_params;

void display_init() {
    // Configuración del hardware I2C
    u8g2_esp32_hal_t u8g2_esp32_hal = U8G2_ESP32_HAL_DEFAULT;
    u8g2_esp32_hal.sda = PIN_SDA;
    u8g2_esp32_hal.scl = PIN_SCL;
    u8g2_esp32_hal_init(u8g2_esp32_hal);

    // Configuración del display SSD1306
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(
        &u8g2, 
        U8G2_R0, 
        u8g2_esp32_i2c_byte_cb, 
        u8g2_esp32_gpio_and_delay_cb
    );

    // Dirección I2C del display
    u8x8_SetI2CAddress(&u8g2.u8x8, 0x78);

    //Semaforo para actualizar display
    display_params.display_mutex = xSemaphoreCreateMutex();

    // Inicialización y encendido del display
    u8g2_InitDisplay(&u8g2);
    u8g2_SetPowerSave(&u8g2, 0); // Desactivar modo de ahorro de energía
}

void task_display_init(void* pvParameters) {
    display_init();
    vTaskDelete(NULL); 
}

void task_display_print(void* pvParameters) {

}
