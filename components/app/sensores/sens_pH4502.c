/**
 * @file sens_pH4502.c
 * @brief Implementación del manejo del sensor de pH PH-4502C
 */

#include "sens_pH4502.h"

#define TAG "SENS_PH4502"

// Calibración básica
#define PH4_VOLTAGE   3.00f   // Voltaje medido en pH 4.0
#define PH7_VOLTAGE   2.50f   // Voltaje medido en pH 7.0

void task_sens_pH4502_read(void *pvParameters)
{
    ESP_LOGI(TAG, "Task de lectura de pH iniciada");

    while (1) {
        int16_t adc_raw = 0;
        float voltaje = 0.0f;
        esp_err_t err;

        // Solicita conversión single-shot
        err = drv_ads1115_start_single(2, ADS1115_PGA_4_096V);
        vTaskDelay(pdMS_TO_TICKS(10)); // tiempo de conversión (~8 ms @128SPS)

        if (err == ESP_OK) {
            err = drv_ads1115_read_single(&adc_raw, &voltaje, 4.096f);
            if (err == ESP_OK) {
                float ph = sens_pH4502_voltaje_to_pH(voltaje);
                ESP_LOGI(TAG, "pH: %.2f (%.3f V)", ph, voltaje);
            } else {
                ESP_LOGW(TAG, "Error al leer ADC: %s", esp_err_to_name(err));
            }
        } else {
            ESP_LOGW(TAG, "Error al iniciar conversión: %s", esp_err_to_name(err));
        }

        vTaskDelay(200); // leer cada 1 s
    }
}

/**
 * @brief Conversión lineal de voltaje a pH (calibración simple)
 */
float sens_pH4502_voltaje_to_pH(float voltaje)
{
    // Ecuación lineal entre dos puntos: (pH4_V, 4.0) y (pH7_V, 7.0)
    float slope = (7.0f - 4.0f) / (PH7_VOLTAGE - PH4_VOLTAGE);
    float ph = 7.0f + slope * (voltaje - PH7_VOLTAGE);

    // Limitar rango
    if (ph < 0.0f) ph = 0.0f;
    if (ph > 14.0f) ph = 14.0f;
    return ph;
}

esp_err_t sens_pH4502_read(float *ph)
{
    int16_t adc_raw = 0;
    float voltaje = 0.0f;

    esp_err_t err = drv_ads1115_start_single(2, ADS1115_PGA_4_096V);
    if (err != ESP_OK) {
        return err;
    }

    err = drv_ads1115_read_single(&adc_raw, &voltaje, 4.096f);
    if (err != ESP_OK) {
        return err;
    }

    *ph = sens_pH4502_voltaje_to_pH(voltaje);
    return ESP_OK;
}
