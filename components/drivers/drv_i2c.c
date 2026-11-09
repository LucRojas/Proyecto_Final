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

static const char *TAG = "DRV_I2C";

static i2c_master_bus_handle_t i2c_bus_handle = NULL;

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

    ret = i2c_new_master_bus(&bus_cfg, &i2c_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error creando bus I2C: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Bus I2C inicializado en SDA=%d, SCL=%d, Freq=%dHz",
             I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO, I2C_MASTER_FREQ_HZ);

    return ESP_OK;
}

esp_err_t drv_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    if (i2c_bus_handle == NULL) return ESP_FAIL;

    i2c_master_dev_handle_t dev_handle;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(i2c_bus_handle, &dev_cfg, &dev_handle);
    if (ret != ESP_OK) return ret;

    ret = i2c_master_transmit(dev_handle, data, len, I2C_MASTER_TIMEOUT_MS);
    i2c_master_bus_rm_device(dev_handle);

    return ret;
}

esp_err_t drv_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    if (i2c_bus_handle == NULL) return ESP_FAIL;

    i2c_master_dev_handle_t dev_handle;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(i2c_bus_handle, &dev_cfg, &dev_handle);
    if (ret != ESP_OK) return ret;

    ret = i2c_master_receive(dev_handle, data, len, I2C_MASTER_TIMEOUT_MS);
    i2c_master_bus_rm_device(dev_handle);

    return ret;
}

esp_err_t drv_i2c_write_read(uint8_t addr, uint8_t reg, uint8_t *data, size_t len)
{
    if (i2c_bus_handle == NULL) return ESP_FAIL;

    i2c_master_dev_handle_t dev_handle;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(i2c_bus_handle, &dev_cfg, &dev_handle);
    if (ret != ESP_OK) return ret;

    ret = i2c_master_transmit_receive(dev_handle, &reg, 1, data, len, I2C_MASTER_TIMEOUT_MS);
    i2c_master_bus_rm_device(dev_handle);

    return ret;
}

void task_drv_i2c_init(void* pvParameters){
    drv_i2c_init();
    vTaskDelete(NULL);
}
