/**
 * @file drv_ads1115.c
 * @brief Implementación del driver del ADC ADS1115 usando drv_i2c (ESP-IDF v5.x).
 *
 * Este módulo proporciona funciones básicas para inicializar, configurar
 * y leer valores desde el ADC ADS1115 mediante el bus I2C.
 *
 * @author
 *      Luciano Rojas
 * @date
 *      2025-10
 */

#include "drv_ads1115.h"
#include "drv_i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "string.h"

static const char *TAG = "DRV_ADS1115";

/* A 128 SPS una conversión tarda 7,8 ms (+10 % de tolerancia): se esperan >= 10 ms. */
#define ADS1115_CONV_WAIT_TICKS   (pdMS_TO_TICKS(10) + 1)
#define ADS1115_CONV_POLL_RETRIES 5

// Semáforo global para acceso al ADS1115
SemaphoreHandle_t xSemaphoreADS1115 = NULL;

static inline uint16_t drv_ads1115_swap16(uint16_t val)
{
    return (val << 8) | (val >> 8);
}

/**
 * @brief Escribe un valor de 16 bits en un registro del ADS1115.
 */
esp_err_t drv_ads1115_write_register(uint8_t reg, uint16_t value)
{
    uint8_t data[3];
    data[0] = reg;
    value = drv_ads1115_swap16(value);
    memcpy(&data[1], &value, 2);
    return drv_i2c_write(ADS1115_I2C_ADDRESS, data, sizeof(data));
}

/**
 * @brief Lee un valor de 16 bits desde un registro del ADS1115.
 */
esp_err_t drv_ads1115_read_register(uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    esp_err_t ret = drv_i2c_write_read(ADS1115_I2C_ADDRESS, reg, data, sizeof(data));
    if (ret == ESP_OK)
        *value = drv_ads1115_swap16(*(uint16_t *)data);
    return ret;
}

/**
 * @brief Espera el fin de una conversión single-shot (bit OS en 1) con timeout.
 */
static esp_err_t drv_ads1115_wait_conversion(void)
{
    vTaskDelay(ADS1115_CONV_WAIT_TICKS);

    for (int i = 0; i < ADS1115_CONV_POLL_RETRIES; i++) {
        uint16_t cfg_read = 0;
        esp_err_t ret = drv_ads1115_read_register(ADS1115_REG_CONFIG, &cfg_read);
        if (ret != ESP_OK) {
            return ret;
        }
        if (cfg_read & ADS1115_OS_SINGLE) {
            return ESP_OK;
        }
        vTaskDelay(1);
    }
    return ESP_ERR_TIMEOUT;
}

/**
 * @brief Inicializa el ADS1115 con configuración por defecto.
 */
esp_err_t drv_ads1115_init(void)
{
    if (xSemaphoreADS1115 == NULL)
    {
        xSemaphoreADS1115 = xSemaphoreCreateMutex();
        if (!xSemaphoreADS1115) {
            ESP_LOGE(TAG, "Error creando semáforo ADS1115");
            return ESP_FAIL;
        }
        ESP_LOGI(TAG, "Semáforo ADS1115 creado");
    }

    uint16_t config = ADS1115_OS_SINGLE |
                      ADS1115_MUX_AIN0_GND |
                      ADS1115_PGA_4_096V |
                      ADS1115_MODE_SINGLESHOT |
                      ADS1115_DR_128SPS |
                      ADS1115_COMP_DISABLE;

    esp_err_t ret = drv_ads1115_write_register(ADS1115_REG_CONFIG, config);
    if (ret == ESP_OK)
        ESP_LOGI(TAG, "ADS1115 inicializado (AIN0, ±4.096V, single-shot, 128SPS)");
    else
        ESP_LOGE(TAG, "Error inicializando ADS1115: %s", esp_err_to_name(ret));

    return ret;
}

/**
 * @brief Inicia una conversión en un canal determinado.
 * @param channel Canal de entrada (0–3)
 * @param pga Configuración de ganancia (ADS1115_PGA_x)
 */
esp_err_t drv_ads1115_start_single(uint8_t channel, uint16_t pga)
{
    if (xSemaphoreADS1115 == NULL)
        return ESP_ERR_INVALID_STATE;

    xSemaphoreTake(xSemaphoreADS1115, portMAX_DELAY);

    uint16_t mux;
    switch (channel)
    {
        case 0: mux = ADS1115_MUX_AIN0_GND; break;
        case 1: mux = ADS1115_MUX_AIN1_GND; break;
        case 2: mux = ADS1115_MUX_AIN2_GND; break;
        case 3: mux = ADS1115_MUX_AIN3_GND; break;
        default:
            xSemaphoreGive(xSemaphoreADS1115);
            return ESP_ERR_INVALID_ARG;
    }

    uint16_t config = ADS1115_OS_SINGLE | mux | pga |
                      ADS1115_MODE_SINGLESHOT |
                      ADS1115_DR_128SPS |
                      ADS1115_COMP_DISABLE;

    esp_err_t ret = drv_ads1115_write_register(ADS1115_REG_CONFIG, config);

    if (ret == ESP_OK) {
        ret = drv_ads1115_wait_conversion();
    }

    xSemaphoreGive(xSemaphoreADS1115);
    return ret;
}

/**
 * @brief Lee el resultado de la última conversión.
 * @param raw Valor crudo (ADC)
 * @param voltage Valor convertido en voltaje
 * @param vref Rango de referencia (por ejemplo, 4.096)
 */
esp_err_t drv_ads1115_read_single(int16_t *raw, float *voltage, float vref)
{
    if (!xSemaphoreADS1115)
        return ESP_ERR_INVALID_STATE;

    xSemaphoreTake(xSemaphoreADS1115, portMAX_DELAY);

    uint16_t value;
    esp_err_t ret = drv_ads1115_read_register(ADS1115_REG_CONVERSION, &value);

    if (ret == ESP_OK) {
        *raw = (int16_t)value;
        *voltage = ((float)(*raw) * vref) / 32768.0f;
    }

    xSemaphoreGive(xSemaphoreADS1115);
    return ret;
}

/**
 * @brief Lee un canal completo (configura, espera conversión y lee) de forma atómica.
 *
 * A diferencia de usar drv_ads1115_start_single() + drv_ads1115_read_single() por
 * separado, esta función toma el mutex una única vez durante toda la transacción,
 * evitando que otra tarea reconfigure el MUX entre el inicio y la lectura.
 *
 * @param channel Canal de entrada (0–3)
 * @param pga Configuración de ganancia (ADS1115_PGA_x)
 * @param vref Rango de referencia acorde al PGA (por ejemplo, 4.096)
 * @param raw Valor crudo (ADC)
 * @param voltage Valor convertido en voltaje
 * @return ESP_OK si la lectura fue exitosa.
 */
esp_err_t drv_ads1115_read_channel(uint8_t channel, uint16_t pga, float vref,
                                   int16_t *raw, float *voltage)
{
    if (xSemaphoreADS1115 == NULL)
        return ESP_ERR_INVALID_STATE;

    uint16_t mux;
    switch (channel)
    {
        case 0: mux = ADS1115_MUX_AIN0_GND; break;
        case 1: mux = ADS1115_MUX_AIN1_GND; break;
        case 2: mux = ADS1115_MUX_AIN2_GND; break;
        case 3: mux = ADS1115_MUX_AIN3_GND; break;
        default: return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(xSemaphoreADS1115, portMAX_DELAY);

    uint16_t config = ADS1115_OS_SINGLE | mux | pga |
                      ADS1115_MODE_SINGLESHOT |
                      ADS1115_DR_128SPS |
                      ADS1115_COMP_DISABLE;

    esp_err_t ret = drv_ads1115_write_register(ADS1115_REG_CONFIG, config);

    if (ret == ESP_OK) {
        ret = drv_ads1115_wait_conversion();
    }

    if (ret == ESP_OK) {
        uint16_t value;
        ret = drv_ads1115_read_register(ADS1115_REG_CONVERSION, &value);
        if (ret == ESP_OK) {
            *raw = (int16_t)value;
            *voltage = ((float)(*raw) * vref) / 32768.0f;
        }
    }

    xSemaphoreGive(xSemaphoreADS1115);
    return ret;
}

/**
 * @brief Tarea de inicialización para el ADS1115.
 */
void task_drv_ads1115_init(void *pvParameters)
{
    drv_ads1115_init();
    vTaskDelete(NULL);
}
