#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "drv_flash.h"
#include "app_display.h"
#include "drv_ads1115.h"
#include "sens_ds18b20.h"
#include "sens_turb0189.h"
#include "sens_pH4502.h"
#include "sens_TDS.h"
#include "drv_i2c.h"
#include <stdint.h>

// Semáforo para indicar que el display está inicializado
SemaphoreHandle_t display_ready_sem;
SemaphoreHandle_t sensor_ready_sem; 

void app_main(void)
{
    // Inicializar flash
    drv_flash_init();

    xTaskCreate(task_drv_i2c_init, "i2c_init", 4096, NULL, 6, NULL);

    sens_ds18b20_set_config(GPIO_NUM_4, 12);


    // Crear semáforo binario
    display_ready_sem = xSemaphoreCreateBinary();
    sensor_ready_sem = xSemaphoreCreateBinary();

    // Inicializar display (tarea separada)
    xTaskCreate(task_app_display_init, "display_init", 8192, NULL, 5, NULL);

    xTaskCreate(task_drv_ads1115_init, "adc_init", 8192, NULL, 5, NULL);

    // Inicializar sensor (task se auto-elimina después)
    xTaskCreate(task_sens_ds18b20_init, "ds18b20_init", 3072, NULL, 5, NULL);

    // Crear task de lectura periódica de temperatura
    xTaskCreate(task_sens_ds18b20_read, "ds18b20_read", 3072, NULL, 5, NULL);

    xTaskCreate(task_sens_turb0189_read, "turb0189_read", 3072, NULL, 5, NULL);
    
    xTaskCreate(task_sens_TDS_read, "TDS_read", 3072, NULL, 5, NULL);

    xTaskCreate(task_sens_pH4502_read, "pH4502_read", 3072, NULL, 5, NULL);

}
