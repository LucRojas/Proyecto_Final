/**
 * @file sens_TDS.c
 * @brief Implementación del manejo del sensor de TDS.
 */

#include "sens_TDS.h"
#include "drv_ads1115.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "SENS_TDS"

void task_sens_TDS_read(void *pvParameters)
{
    ESP_LOGI(TAG, "Task de lectura de TDS iniciada");

    while (1)
    {
        int16_t adc_raw = 0;
        float voltaje = 0;

        esp_err_t err = drv_ads1115_start_single(1, ADS1115_PGA_2_048V); // Canal AIN1
        if (err == ESP_OK)
        {
            drv_ads1115_read_single(&adc_raw, &voltaje, 4.096);
            ESP_LOGI(TAG, "TDS: %.3f V", voltaje);
        }
        else
        {
            ESP_LOGW(TAG, "Error al leer TDS: %s", esp_err_to_name(err));
        }

        vTaskDelay(200);
    }
}

esp_err_t sens_TDS_read_voltage(float *voltage)
{
    int16_t adc_raw = 0;

    esp_err_t err = drv_ads1115_start_single(1, ADS1115_PGA_2_048V);
    if (err != ESP_OK) {
        return err;
    }

    return drv_ads1115_read_single(&adc_raw, voltage, 4.096f);
}