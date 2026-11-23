/**
 * @file drv_i2c.c
 * @brief Implementación del driver I2C usando ESP-IDF v5.x (i2c_master.h).
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#include "drv_i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define I2C_MAX_DEVICES     4

static const char *TAG = "DRV_I2C";

typedef struct {
    uint8_t addr;
    i2c_master_dev_handle_t handle;
} i2c_dev_entry_t;

static i2c_master_bus_handle_t i2c_bus_handle = NULL;
static SemaphoreHandle_t i2c_mutex = NULL;
static i2c_dev_entry_t i2c_devices[I2C_MAX_DEVICES];
static uint8_t i2c_device_count = 0;

esp_err_t drv_i2c_init(void)
{
    esp_err_t ret;

    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_MASTER_PORT,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_mutex = xSemaphoreCreateMutex();
    if (i2c_mutex == NULL) {
        ESP_LOGE(TAG, "Error creando mutex I2C");
        return ESP_ERR_NO_MEM;
    }

    ret = i2c_new_master_bus(&bus_cfg, &i2c_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error creando bus I2C: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Bus I2C inicializado en SDA=%d, SCL=%d, Freq=%dHz",
             I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO, I2C_MASTER_FREQ_HZ);

    return ESP_OK;
}

/* Devuelve el handle de la dirección, creándolo una sola vez (llamar con el mutex tomado). */
static esp_err_t drv_i2c_get_device(uint8_t addr, i2c_master_dev_handle_t *dev_handle)
{
    for (uint8_t i = 0; i < i2c_device_count; i++) {
        if (i2c_devices[i].addr == addr) {
            *dev_handle = i2c_devices[i].handle;
            return ESP_OK;
        }
    }

    if (i2c_device_count >= I2C_MAX_DEVICES) {
        ESP_LOGE(TAG, "Sin lugar para el dispositivo 0x%02X", addr);
        return ESP_ERR_NO_MEM;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(i2c_bus_handle, &dev_cfg, dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error agregando dispositivo 0x%02X: %s", addr, esp_err_to_name(ret));
        return ret;
    }

    i2c_devices[i2c_device_count].addr = addr;
    i2c_devices[i2c_device_count].handle = *dev_handle;
    i2c_device_count++;
    return ESP_OK;
}

static esp_err_t drv_i2c_xfer(uint8_t addr, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    if (i2c_bus_handle == NULL || i2c_mutex == NULL) return ESP_FAIL;

    xSemaphoreTake(i2c_mutex, portMAX_DELAY);

    i2c_master_dev_handle_t dev_handle;
    esp_err_t ret = drv_i2c_get_device(addr, &dev_handle);
    if (ret == ESP_OK) {
        if (tx_len && rx_len) {
            ret = i2c_master_transmit_receive(dev_handle, tx, tx_len, rx, rx_len, I2C_MASTER_TIMEOUT_MS);
        } else if (tx_len) {
            ret = i2c_master_transmit(dev_handle, tx, tx_len, I2C_MASTER_TIMEOUT_MS);
        } else {
            ret = i2c_master_receive(dev_handle, rx, rx_len, I2C_MASTER_TIMEOUT_MS);
        }
    }

    xSemaphoreGive(i2c_mutex);
    return ret;
}

esp_err_t drv_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    return drv_i2c_xfer(addr, data, len, NULL, 0);
}

esp_err_t drv_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    return drv_i2c_xfer(addr, NULL, 0, data, len);
}

esp_err_t drv_i2c_write_read(uint8_t addr, uint8_t reg, uint8_t *data, size_t len)
{
    return drv_i2c_xfer(addr, &reg, 1, data, len);
}

esp_err_t drv_i2c_probe(uint8_t addr)
{
    if (i2c_bus_handle == NULL || i2c_mutex == NULL) return ESP_FAIL;

    xSemaphoreTake(i2c_mutex, portMAX_DELAY);
    esp_err_t ret = i2c_master_probe(i2c_bus_handle, addr, I2C_MASTER_TIMEOUT_MS);
    xSemaphoreGive(i2c_mutex);
    return ret;
}

void task_drv_i2c_init(void* pvParameters){
    drv_i2c_init();
    vTaskDelete(NULL);
}
