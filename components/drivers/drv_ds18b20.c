/**
 * @file drv_ds18b20.c
 * @brief Implementación del driver DS18B20
 */

#include "drv_ds18b20.h"
#include "ds18b20.h"
#include "onewire_bus.h"
#include "onewire_device.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

static const char *TAG = "DRV_DS18B20";

#define DRV_DS18B20_MAX_DEVICES 8

/* Tiempo de conversión por resolución (9-12 bits), índice = resolución - 9. */
static const uint32_t DRV_DS18B20_CONVERSION_DELAY_MS[] = {100, 200, 400, 800};

typedef struct {
    onewire_bus_handle_t bus_handle;
    ds18b20_device_handle_t device_handle;
    ds18b20_device_handle_t device_handles[DRV_DS18B20_MAX_DEVICES];
    uint8_t device_count;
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
    onewire_device_t next_onewire_device;

    ret = onewire_new_device_iter(sensor->bus_handle, &iter);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al crear iterador de dispositivos");
        onewire_bus_del(sensor->bus_handle);
        free(sensor);
        return ret;
    }

    sensor->device_count = 0;
    esp_err_t search_result = ESP_OK;

    do {
        search_result = onewire_device_iter_get_next(iter, &next_onewire_device);
        if (search_result == ESP_OK) {
            if (sensor->device_count >= DRV_DS18B20_MAX_DEVICES) {
                ESP_LOGW(TAG, "Se alcanzó el máximo de dispositivos (%d)", DRV_DS18B20_MAX_DEVICES);
                break;
            }

            uint8_t *addr = (uint8_t *)&next_onewire_device.address;
            ESP_LOGI(TAG, "Dispositivo %d encontrado - ROM: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",
                     sensor->device_count,
                     addr[0], addr[1], addr[2], addr[3],
                     addr[4], addr[5], addr[6], addr[7]);

            ds18b20_config_t ds_cfg = {};
            ret = ds18b20_new_device_from_enumeration(&next_onewire_device, &ds_cfg,
                                                      &sensor->device_handles[sensor->device_count]);
            if (ret == ESP_OK) {
                sensor->device_count++;
            } else {
                ESP_LOGW(TAG, "No se pudo crear dispositivo DS18B20 desde enumeración");
            }
        }
    } while (search_result != ESP_ERR_NOT_FOUND);

    onewire_del_device_iter(iter);

    if (sensor->device_count == 0) {
        ESP_LOGE(TAG, "No se encontraron dispositivos DS18B20");
        onewire_bus_del(sensor->bus_handle);
        free(sensor);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "Se encontraron %d dispositivo(s) DS18B20", sensor->device_count);

    sensor->device_handle = sensor->device_handles[0];

    for (int i = 0; i < sensor->device_count; i++) {
        ds18b20_set_resolution(sensor->device_handles[i], (ds18b20_resolution_t)sensor->resolution);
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

    vTaskDelay(pdMS_TO_TICKS(DRV_DS18B20_CONVERSION_DELAY_MS[sensor->resolution - 9]));

    ret = ds18b20_get_temperature(sensor->device_handle, temperature);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al leer temperatura");
        return ret;
    }

    ESP_LOGD(TAG, "Temperatura leída: %.2f °C", *temperature);
    return ESP_OK;
}

esp_err_t drv_ds18b20_get_device_count(drv_ds18b20_handle_t handle, uint8_t *device_count)
{
    if (handle == NULL || device_count == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    drv_ds18b20_sensor_t *sensor = (drv_ds18b20_sensor_t *)handle;
    *device_count = sensor->device_count;

    return ESP_OK;
}

esp_err_t drv_ds18b20_read_temperature_by_index(drv_ds18b20_handle_t handle,
                                                 uint8_t device_index,
                                                 float *temperature)
{
    if (handle == NULL || temperature == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    drv_ds18b20_sensor_t *sensor = (drv_ds18b20_sensor_t *)handle;

    if (device_index >= sensor->device_count) {
        ESP_LOGE(TAG, "Índice de dispositivo inválido: %d", device_index);
        return ESP_ERR_NOT_FOUND;
    }

    esp_err_t ret = ds18b20_trigger_temperature_conversion(sensor->device_handles[device_index]);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al iniciar conversión de temperatura");
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(DRV_DS18B20_CONVERSION_DELAY_MS[sensor->resolution - 9]));

    ret = ds18b20_get_temperature(sensor->device_handles[device_index], temperature);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al leer temperatura del dispositivo %d", device_index);
        return ret;
    }

    return ret;
}

esp_err_t drv_ds18b20_set_resolution(drv_ds18b20_handle_t handle, uint8_t resolution)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (resolution < 9 || resolution > 12) {
        ESP_LOGE(TAG, "Resolución inválida: %d", resolution);
        return ESP_ERR_INVALID_ARG;
    }

    drv_ds18b20_sensor_t *sensor = (drv_ds18b20_sensor_t *)handle;

    esp_err_t ret = ESP_OK;
    for (int i = 0; i < sensor->device_count; i++) {
        esp_err_t res = ds18b20_set_resolution(sensor->device_handles[i],
                                               (ds18b20_resolution_t)resolution);
        if (res != ESP_OK) {
            ESP_LOGW(TAG, "Error al configurar resolución del dispositivo %d", i);
            ret = res;
        }
    }

    if (ret == ESP_OK) {
        sensor->resolution = resolution;
        ESP_LOGI(TAG, "Resolución actualizada a %d bits", resolution);
    }

    return ret;
}

esp_err_t drv_ds18b20_deinit(drv_ds18b20_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    drv_ds18b20_sensor_t *sensor = (drv_ds18b20_sensor_t *)handle;

    for (int i = 0; i < sensor->device_count; i++) {
        if (sensor->device_handles[i]) {
            ds18b20_del_device(sensor->device_handles[i]);
        }
    }

    if (sensor->bus_handle) {
        onewire_bus_del(sensor->bus_handle);
    }

    free(sensor);

    ESP_LOGI(TAG, "Sensor DS18B20 desinicializado");
    return ESP_OK;
}
