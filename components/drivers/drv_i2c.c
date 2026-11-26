/**
 * @file drv_i2c.c
 * @brief Bus I2C maestro sobre el driver i2c_master de ESP-IDF.
 *
 * Cada dirección se registra en el bus la primera vez que se usa y su handle se reutiliza.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#include "drv_i2c.h"
#include "hardware.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#define I2C_TIMEOUT_MS  100 /* espera del bus + transferencia */
#define I2C_MAX_DEVICES 4

static const char *TAG = "DRV_I2C";

typedef struct {
    uint8_t addr;
    i2c_master_dev_handle_t handle;
} i2c_device_t;

static i2c_master_bus_handle_t s_bus;
static SemaphoreHandle_t s_mutex;
static i2c_device_t s_devices[I2C_MAX_DEVICES];
static uint8_t s_device_count;

esp_err_t drv_i2c_init(void)
{
    i2c_master_bus_config_t cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = HW_I2C_PORT,
        .sda_io_num = HW_GPIO_I2C_SDA,
        .scl_io_num = HW_GPIO_I2C_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t ret = i2c_new_master_bus(&cfg, &s_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error creando bus I2C: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Bus I2C inicializado en SDA=%d, SCL=%d, Freq=%dHz", HW_GPIO_I2C_SDA, HW_GPIO_I2C_SCL,
             HW_I2C_FREQ_HZ);
    return ESP_OK;
}

/* Llamar con el mutex tomado. */
static esp_err_t i2c_get_device(uint8_t addr, i2c_master_dev_handle_t *handle)
{
    for (uint8_t i = 0; i < s_device_count; i++) {
        if (s_devices[i].addr == addr) {
            *handle = s_devices[i].handle;
            return ESP_OK;
        }
    }

    if (s_device_count >= I2C_MAX_DEVICES) {
        ESP_LOGE(TAG, "Sin lugar para el dispositivo 0x%02X", addr);
        return ESP_ERR_NO_MEM;
    }

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = HW_I2C_FREQ_HZ,
    };
    esp_err_t ret = i2c_master_bus_add_device(s_bus, &cfg, handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error agregando dispositivo 0x%02X: %s", addr, esp_err_to_name(ret));
        return ret;
    }

    s_devices[s_device_count].addr = addr;
    s_devices[s_device_count].handle = *handle;
    s_device_count++;
    return ESP_OK;
}

static esp_err_t i2c_xfer(uint8_t addr, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    if (s_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    i2c_master_dev_handle_t handle;
    esp_err_t ret = i2c_get_device(addr, &handle);
    if (ret == ESP_OK) {
        if (rx_len > 0) {
            ret = i2c_master_transmit_receive(handle, tx, tx_len, rx, rx_len, I2C_TIMEOUT_MS);
        } else {
            ret = i2c_master_transmit(handle, tx, tx_len, I2C_TIMEOUT_MS);
        }
    }
    xSemaphoreGive(s_mutex);
    return ret;
}

esp_err_t drv_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    return i2c_xfer(addr, data, len, NULL, 0);
}

esp_err_t drv_i2c_write_read(uint8_t addr, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_xfer(addr, &reg, 1, data, len);
}

esp_err_t drv_i2c_probe(uint8_t addr)
{
    if (s_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t ret = i2c_master_probe(s_bus, addr, I2C_TIMEOUT_MS);
    xSemaphoreGive(s_mutex);
    return ret;
}
