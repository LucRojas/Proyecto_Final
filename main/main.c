#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "drv_flash.h"


#define TEST_OFFSET     0x1000  // Offset dentro de la partición 'storage'

// Datos a guardar en flash
typedef struct {
    uint8_t contador;
    uint8_t estado;
} flash_data_t;

void app_main(void)
{
    drv_flash_init();

    flash_data_t data;

    // Leer los datos actuales
    drv_flash_read(TEST_OFFSET, &data, sizeof(data));
    ESP_LOGI("FLASH", "Antes: contador=%d estado=%d", data.contador, data.estado);

    // Actualizar contador
    data.contador++;

    // Guardar estructura completa usando buffering
    drv_flash_write(TEST_OFFSET, &data, sizeof(data));

    ESP_LOGI("FLASH", "Después: contador=%d estado=%d", data.contador, data.estado);
}