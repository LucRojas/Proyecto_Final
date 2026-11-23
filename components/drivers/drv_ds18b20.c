/**
 * @file drv_ds18b20.c
 * @brief Sensor de temperatura DS18B20.
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#include "drv_ds18b20.h"
#include "ds18b20.h"
#include "onewire_bus.h"
#include "onewire_device.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <stdlib.h>

/* Tiempo de conversión por resolución (9 a 12 bits), con margen sobre los 93,75/187,5/375/750 ms
 * de la hoja de datos. Índice = resolución - 9. */
static const uint32_t DS18B20_CONVERSION_DELAY_MS[] = { 100, 200, 400, 800 };

static const char *TAG = "DRV_DS18B20";

typedef struct {
    onewire_bus_handle_t bus_handle;
    ds18b20_device_handle_t device_handle;
    uint8_t resolution;
} drv_ds18b20_sensor_t;

esp_err_t drv_ds18b20_init(const drv_ds18b20_config_t *config, drv_ds18b20_handle_t *handle)
{
    if (config == NULL || handle == NULL) {
        ESP_LOGE(TAG, "Argumentos inválidos");
        return ESP_ERR_INVALID_ARG;
    }

    if (config->resolution < 9 || config->resolution > 12) {
        ESP_LOGE(TAG, "Resolución inválida. Debe ser 9, 10, 11 o 12 bits");
        return ESP_ERR_INVALID_ARG;
    }

    drv_ds18b20_sensor_t *sensor = (drv_ds18b20_sensor_t *)calloc(1, sizeof(drv_ds18b20_sensor_t));
    if (sensor == NULL) {
        ESP_LOGE(TAG, "Error al asignar memoria");
        return ESP_ERR_NO_MEM;
    }

    sensor->resolution = config->resolution;

    onewire_bus_config_t bus_config = {
        .bus_gpio_num = config->gpio_pin,
    };

    onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10,
    };

    esp_err_t ret = onewire_new_bus_rmt(&bus_config, &rmt_config, &sensor->bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar bus OneWire: %s", esp_err_to_name(ret));
        free(sensor);
        return ret;
    }

    ESP_LOGI(TAG, "Bus OneWire inicializado en GPIO %d", config->gpio_pin);

    onewire_device_iter_handle_t iter = NULL;
    ret = onewire_new_device_iter(sensor->bus_handle, &iter);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al crear iterador de dispositivos");
        onewire_bus_del(sensor->bus_handle);
        free(sensor);
        return ret;
    }

    uint8_t found = 0;
    onewire_device_t dev;
    while (onewire_device_iter_get_next(iter, &dev) != ESP_ERR_NOT_FOUND) {
        ds18b20_config_t ds_cfg = {};
        if (found == 0 &&
            ds18b20_new_device_from_enumeration(&dev, &ds_cfg, &sensor->device_handle) == ESP_OK) {
            ESP_LOGI(TAG, "DS18B20 encontrado - ROM: %016llX", dev.address);
            found = 1;
        } else if (found > 0) {
            found++;
        }
    }
    onewire_del_device_iter(iter);

    if (found == 0) {
        ESP_LOGE(TAG, "No se encontraron dispositivos DS18B20");
        onewire_bus_del(sensor->bus_handle);
        free(sensor);
        return ESP_ERR_NOT_FOUND;
    }
    if (found > 1) {
        ESP_LOGW(TAG, "%u dispositivos en el bus: se usa el primero", found);
    }

    ret = ds18b20_set_resolution(sensor->device_handle, (ds18b20_resolution_t)sensor->resolution);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "No se pudo configurar la resolución: %s", esp_err_to_name(ret));
    }

    *handle = (drv_ds18b20_handle_t)sensor;
    ESP_LOGI(TAG, "Sensor DS18B20 inicializado correctamente");

    return ESP_OK;
}

esp_err_t drv_ds18b20_read_temperature(drv_ds18b20_handle_t handle, float *temperature)
{
    if (handle == NULL || temperature == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    drv_ds18b20_sensor_t *sensor = (drv_ds18b20_sensor_t *)handle;

    esp_err_t ret = ds18b20_trigger_temperature_conversion(sensor->device_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al iniciar conversión de temperatura");
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(DS18B20_CONVERSION_DELAY_MS[sensor->resolution - 9]));

    ret = ds18b20_get_temperature(sensor->device_handle, temperature);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al leer temperatura");
        return ret;
    }

    ESP_LOGD(TAG, "Temperatura leída: %.2f °C", *temperature);
    return ESP_OK;
}
