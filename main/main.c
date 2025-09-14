#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "drv_flash.h"
#include "app_display.h"
#include "drv_i2c.h"
#include <stdint.h>

// Semáforo para indicar que el display está inicializado
SemaphoreHandle_t display_ready_sem;

void app_main(void)
{
    // Inicializar flash
    drv_flash_init();

    xTaskCreate(task_drv_i2c_init, "i2c_init", 4096, NULL, 6, NULL);


    // Crear semáforo binario
    display_ready_sem = xSemaphoreCreateBinary();

    // Inicializar display (tarea separada)
    //xTaskCreate(task_display_init, "display_init", 8192, NULL, 5, NULL);

    // Ejecutar tarea de impresión en pantalla
    //xTaskCreate(task_display_print, "display_print", 8192, NULL, 5, NULL);
}
