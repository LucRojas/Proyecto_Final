#include "display.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "drv_i2c.h"
#include "drv_flash.h"

#define TEST_OFFSET 0x1000  // Offset dentro de la partición 'storage'
#define TAG "Display"

// Objeto del display
u8g2_t u8g2;
// Parámetros del display (incluye mutex)
display_parameters_t display_params;

// Semáforo externo para sincronizar inicio (declarado en main.c)
extern SemaphoreHandle_t display_ready_sem;

/**
 * @brief Inicializa el display OLED.
 */
void display_init(void){
    
    // Setup del display
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(
        &u8g2,
        U8G2_R0,
        u8g2_esp32_i2c_byte_cb,
        u8g2_esp32_gpio_and_delay_cb
    );

    // Dirección I2C del display
    u8x8_SetI2CAddress(&u8g2.u8x8, 0x78);  // 0x3C << 1

    // Crear mutex
    display_params.display_mutex = xSemaphoreCreateMutex();

    // Inicializar display
    u8g2_InitDisplay(&u8g2);
    u8g2_SetPowerSave(&u8g2, 0);

    ESP_LOGI(TAG, "Display inicializado correctamente");
}

/**
 * @brief Tarea de inicialización del display.
 *
 * @param pvParameters Parámetros de la tarea.
 */
void task_display_init(void* pvParameters){
    display_init();
    // Señal de que el display está listo
    xSemaphoreGive(display_ready_sem);
    vTaskDelete(NULL);
}

/**
 * @brief Tarea para actualizar y mostrar información en el display.
 *
 * @param pvParameters Parámetros de la tarea.
 */
void task_display_print(void* pvParameters){
    // Esperar a que la inicialización esté lista
    xSemaphoreTake(display_ready_sem, portMAX_DELAY);

    flash_data_t data;
    char buffer[32];

    while (1) {
        // Leer de flash
        drv_flash_read(TEST_OFFSET, &data, sizeof(data));

        // Mostrar datos anteriores
        if (xSemaphoreTake(display_params.display_mutex, portMAX_DELAY)) {
            u8g2_ClearBuffer(&u8g2);
            u8g2_SetFont(&u8g2, u8g2_font_ncenB08_tr);
            snprintf(buffer, sizeof(buffer), "Antes: %d/%d", data.contador, data.estado);
            u8g2_DrawStr(&u8g2, 0, 10, buffer);
            u8g2_SendBuffer(&u8g2);
            xSemaphoreGive(display_params.display_mutex);
        }

        // Actualizar y escribir
        data.contador++;
        drv_flash_write(TEST_OFFSET, &data, sizeof(data));

        // Mostrar actualizado
        if (xSemaphoreTake(display_params.display_mutex, portMAX_DELAY)) {
            u8g2_ClearBuffer(&u8g2);
            u8g2_SetFont(&u8g2, u8g2_font_ncenB08_tr);
            snprintf(buffer, sizeof(buffer), "Ahora: %d/%d", data.contador, data.estado);
            u8g2_DrawStr(&u8g2, 0, 10, buffer);
            u8g2_SendBuffer(&u8g2);
            xSemaphoreGive(display_params.display_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
