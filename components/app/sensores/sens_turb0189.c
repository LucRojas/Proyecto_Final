/**
 * @file sens_turb0189.c
 * @brief Implementación del manejo del sensor de turbidez DFRobot SEN0189.
 */

#include "sens_turb0189.h"

#define TAG "SENS_TURB0189"

void task_sens_turb0189_read(void *pvParameters)
{
    ESP_LOGI(TAG, "Task de lectura de turbidez iniciada");

    while(1){
        int16_t adc_raw = 0;
        float voltaje = 0;
        esp_err_t err = drv_ads1115_start_single(SENS_TURB0189, ADS1115_PGA_2_048V);
        if (err == ESP_OK) {
            err = drv_ads1115_read_single(&adc_raw, &voltaje, 4.096);
            
            ESP_LOGI(TAG, "Turbidez: %.3f V", voltaje);
        } else {
            ESP_LOGW(TAG, "Error al leer canal ADC: %s", esp_err_to_name(err));
        }

        vTaskDelay(200);
    }
}