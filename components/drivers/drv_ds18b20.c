/**
 * @file drv_ds18b20.c
 * @brief Sensor de temperatura DS18B20.
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#include "drv_ds18b20.h"
#include "drv_onewire.h"
#include "hardware.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <stdbool.h>

#define DS18B20_CMD_CONVERT_T        0x44
#define DS18B20_CMD_WRITE_SCRATCHPAD 0x4E
#define DS18B20_CMD_READ_SCRATCHPAD  0xBE

/* Scratchpad: temp LSB, temp MSB, TH, TL, configuración, 3 reservados, CRC */
#define DS18B20_SP_LEN    9
#define DS18B20_SP_TH     2
#define DS18B20_SP_TL     3
#define DS18B20_SP_CONFIG 4

#define DS18B20_CONFIG(res) ((uint8_t)((((res) - 9) << 5) | 0x1F)) /* R1 R0 en los bits 6 y 5 */
#define DS18B20_TEMP_POR    0x0550 /* 85 °C: valor de encendido, la conversión no se hizo */

/* Tiempo de conversión por resolución (9 a 12 bits), con margen sobre los 93,75/187,5/375/750 ms
 * de la hoja de datos. Índice = resolución - 9. */
static const uint32_t DS18B20_CONVERSION_DELAY_MS[] = { 100, 200, 400, 800 };

static const char *TAG = "DRV_DS18B20";

static uint8_t s_resolution;

/* Llamar con la transacción abierta. */
static esp_err_t ds18b20_comando(uint8_t cmd)
{
    esp_err_t ret = drv_onewire_reset();
    if (ret == ESP_OK) {
        drv_onewire_write_byte(ONEWIRE_CMD_SKIP_ROM);
        drv_onewire_write_byte(cmd);
    }
    return ret;
}

static esp_err_t ds18b20_leer_scratchpad(uint8_t sp[DS18B20_SP_LEN])
{
    drv_onewire_begin();
    esp_err_t ret = ds18b20_comando(DS18B20_CMD_READ_SCRATCHPAD);
    if (ret == ESP_OK) {
        for (int i = 0; i < DS18B20_SP_LEN; i++) {
            sp[i] = drv_onewire_read_byte();
        }
    }
    drv_onewire_end();

    /* Con la línea en bajo todo se lee 0x00 y el CRC también da 0: el reset ya lo descarta. */
    if (ret == ESP_OK && drv_onewire_crc8(sp, DS18B20_SP_LEN - 1) != sp[DS18B20_SP_LEN - 1]) {
        ret = ESP_ERR_INVALID_CRC;
    }
    return ret;
}

/* TH y TL se reescriben con su valor: solo cambia la configuración. No se copia a la EEPROM. */
static esp_err_t ds18b20_escribir_config(const uint8_t sp[DS18B20_SP_LEN], uint8_t config)
{
    drv_onewire_begin();
    esp_err_t ret = ds18b20_comando(DS18B20_CMD_WRITE_SCRATCHPAD);
    if (ret == ESP_OK) {
        drv_onewire_write_byte(sp[DS18B20_SP_TH]);
        drv_onewire_write_byte(sp[DS18B20_SP_TL]);
        drv_onewire_write_byte(config);
    }
    drv_onewire_end();
    return ret;
}

esp_err_t drv_ds18b20_init(uint8_t resolution)
{
    if (resolution < 9 || resolution > 12) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = drv_onewire_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al configurar el bus 1-Wire: %s", esp_err_to_name(ret));
        return ret;
    }

    uint8_t sp[DS18B20_SP_LEN];
    ret = ds18b20_leer_scratchpad(sp);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "El DS18B20 no responde: %s", esp_err_to_name(ret));
        return ESP_ERR_NOT_FOUND;
    }

    /* Se relee para confirmar que la configuración quedó escrita. */
    uint8_t config = DS18B20_CONFIG(resolution);
    ret = ds18b20_escribir_config(sp, config);
    if (ret == ESP_OK) {
        ret = ds18b20_leer_scratchpad(sp);
    }
    if (ret == ESP_OK && sp[DS18B20_SP_CONFIG] != config) {
        ret = ESP_ERR_INVALID_RESPONSE;
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo configurar la resolucion: %s", esp_err_to_name(ret));
        return ret;
    }

    s_resolution = resolution;
    ESP_LOGI(TAG, "DS18B20 inicializado (GPIO%d, %u bits)", HW_GPIO_DS18B20, resolution);
    return ESP_OK;
}

esp_err_t drv_ds18b20_read_temperature(float *temperature)
{
    if (s_resolution == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    drv_onewire_begin();
    esp_err_t ret = ds18b20_comando(DS18B20_CMD_CONVERT_T);
    drv_onewire_end();
    if (ret != ESP_OK) {
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(DS18B20_CONVERSION_DELAY_MS[s_resolution - 9]));

    uint8_t sp[DS18B20_SP_LEN];
    ret = ds18b20_leer_scratchpad(sp);
    if (ret != ESP_OK) {
        return ret;
    }

    int16_t raw = (int16_t)(((uint16_t)sp[1] << 8) | sp[0]);
    if (raw == DS18B20_TEMP_POR) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    /* Por debajo de 12 bits los LSB quedan indefinidos. Se usa la resolución que informa el
     * sensor: si se reinició, volvió a la de su EEPROM. */
    int bits_indefinidos = 3 - ((sp[DS18B20_SP_CONFIG] >> 5) & 0x03);
    raw &= (int16_t)~((1 << bits_indefinidos) - 1);

    *temperature = raw / 16.0f;
    return ESP_OK;
}
