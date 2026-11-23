/**
 * @file drv_ads1115.c
 * @brief ADC ADS1115 sobre drv_i2c.
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#include "drv_ads1115.h"
#include "drv_i2c.h"
#include "hardware.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"

/* A 128 SPS la conversión tarda 7,8 ms (+10 % de tolerancia): se esperan al menos 10 ms. */
#define ADS1115_CONV_WAIT_TICKS   (pdMS_TO_TICKS(10) + 1)
#define ADS1115_CONV_POLL_RETRIES 5

static const char *TAG = "DRV_ADS1115";

static SemaphoreHandle_t s_mutex;
static uint32_t s_consecutive_failures;

/* El ADS1115 transmite y recibe los registros con el MSB primero. */
static esp_err_t ads1115_write_register(uint8_t reg, uint16_t value)
{
    uint8_t data[3] = { reg, (uint8_t)(value >> 8), (uint8_t)value };
    return drv_i2c_write(HW_I2C_ADDR_ADS1115, data, sizeof(data));
}

static esp_err_t ads1115_read_register(uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    esp_err_t ret = drv_i2c_write_read(HW_I2C_ADDR_ADS1115, reg, data, sizeof(data));
    if (ret == ESP_OK) {
        *value = ((uint16_t)data[0] << 8) | data[1];
    }
    return ret;
}

static esp_err_t ads1115_wait_conversion(void)
{
    vTaskDelay(ADS1115_CONV_WAIT_TICKS);

    for (int i = 0; i < ADS1115_CONV_POLL_RETRIES; i++) {
        uint16_t cfg = 0;
        esp_err_t ret = ads1115_read_register(ADS1115_REG_CONFIG, &cfg);
        if (ret != ESP_OK) {
            return ret;
        }
        if (cfg & ADS1115_OS_SINGLE) {
            return ESP_OK;
        }
        vTaskDelay(1);
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t drv_ads1115_init(void)
{
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    uint16_t config = ADS1115_OS_SINGLE | ADS1115_MUX_AIN0_GND | ADS1115_PGA_4_096V |
                      ADS1115_MODE_SINGLESHOT | ADS1115_DR_128SPS | ADS1115_COMP_DISABLE;

    esp_err_t ret = ads1115_write_register(ADS1115_REG_CONFIG, config);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ADS1115 inicializado (AIN0, +-4.096V, single-shot, 128SPS)");
    } else {
        ESP_LOGE(TAG, "Error inicializando ADS1115: %s", esp_err_to_name(ret));
    }
    return ret;
}

esp_err_t drv_ads1115_read_channel(uint8_t channel, uint16_t pga, float vref, int16_t *raw, float *voltage)
{
    if (s_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t mux;
    switch (channel) {
        case 0:
            mux = ADS1115_MUX_AIN0_GND;
            break;
        case 1:
            mux = ADS1115_MUX_AIN1_GND;
            break;
        case 2:
            mux = ADS1115_MUX_AIN2_GND;
            break;
        case 3:
            mux = ADS1115_MUX_AIN3_GND;
            break;
        default:
            return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    uint16_t config =
        ADS1115_OS_SINGLE | mux | pga | ADS1115_MODE_SINGLESHOT | ADS1115_DR_128SPS | ADS1115_COMP_DISABLE;
    esp_err_t ret = ads1115_write_register(ADS1115_REG_CONFIG, config);
    if (ret == ESP_OK) {
        ret = ads1115_wait_conversion();
    }
    if (ret == ESP_OK) {
        uint16_t value;
        ret = ads1115_read_register(ADS1115_REG_CONVERSION, &value);
        if (ret == ESP_OK) {
            *raw = (int16_t)value;
            *voltage = ((float)(*raw) * vref) / 32768.0f;
        }
    }
    s_consecutive_failures = (ret == ESP_OK) ? 0 : s_consecutive_failures + 1;

    xSemaphoreGive(s_mutex);
    return ret;
}

uint32_t drv_ads1115_consecutive_failures(void)
{
    return s_consecutive_failures;
}
