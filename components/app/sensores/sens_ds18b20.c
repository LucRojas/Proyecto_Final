/**
 * @file sens_ds18b20.c
 * @brief Implementación del driver DS18B20
 */

#include "sens_ds18b20.h"
#include "ds18b20.h"
#include "onewire_bus.h"
#include "onewire_device.h"
#include "esp_log.h"
#include <string.h>
#include <stdlib.h>

static const char *TAG = "SENS_DS18B20";

#define SENS_DS18B20_MAX_DEVICES  8

extern SemaphoreHandle_t sensor_ready_sem;

/**
 * @brief Estructura interna del handle del sensor
 */
typedef struct {
    onewire_bus_handle_t bus_handle;
    ds18b20_device_handle_t device_handle;
    ds18b20_device_handle_t device_handles[SENS_DS18B20_MAX_DEVICES];
    uint8_t device_count;
    uint8_t resolution;
} sens_ds18b20_sensor_t;

esp_err_t sens_ds18b20_init(const sens_ds18b20_config_t *config, sens_ds18b20_handle_t *handle)
{
    if (config == NULL || handle == NULL) {
        ESP_LOGE(TAG, "Argumentos inválidos");
        return ESP_ERR_INVALID_ARG;
    }

    // Validar resolución
    if (config->resolution < 9 || config->resolution > 12) {
        ESP_LOGE(TAG, "Resolución inválida. Debe ser 9, 10, 11 o 12 bits");
        return ESP_ERR_INVALID_ARG;
    }

    // Asignar memoria para la estructura
    sens_ds18b20_sensor_t *sensor = (sens_ds18b20_sensor_t *)calloc(1, sizeof(sens_ds18b20_sensor_t));
    if (sensor == NULL) {
        ESP_LOGE(TAG, "Error al asignar memoria");
        return ESP_ERR_NO_MEM;
    }

    sensor->resolution = config->resolution;

    // Configurar el bus OneWire
    onewire_bus_config_t bus_config = {
        .bus_gpio_num = config->gpio_pin,
    };
    
    onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10,
    };

    // Inicializar el bus OneWire usando RMT
    esp_err_t ret = onewire_new_bus_rmt(&bus_config, &rmt_config, &sensor->bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar bus OneWire: %s", esp_err_to_name(ret));
        free(sensor);
        return ret;
    }

    ESP_LOGI(TAG, "Bus OneWire inicializado en GPIO %d", config->gpio_pin);

    // Crear iterador para buscar dispositivos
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
    
    // Buscar todos los dispositivos DS18B20 en el bus
    do {
        search_result = onewire_device_iter_get_next(iter, &next_onewire_device);
        if (search_result == ESP_OK) {
            if (sensor->device_count >= SENS_DS18B20_MAX_DEVICES) {
                ESP_LOGW(TAG, "Se alcanzó el máximo de dispositivos (%d)", SENS_DS18B20_MAX_DEVICES);
                break;
            }
            
            // Convertir dirección a bytes para logging
            uint8_t *addr = (uint8_t *)&next_onewire_device.address;
            ESP_LOGI(TAG, "Dispositivo %d encontrado - ROM: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",
                     sensor->device_count,
                     addr[0], addr[1], addr[2], addr[3],
                     addr[4], addr[5], addr[6], addr[7]);
            
            // Crear dispositivo DS18B20 desde la enumeración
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

    // El primer dispositivo es el principal
    sensor->device_handle = sensor->device_handles[0];

    // Configurar resolución para todos los dispositivos
    for (int i = 0; i < sensor->device_count; i++) {
        ds18b20_set_resolution(sensor->device_handles[i], (ds18b20_resolution_t)sensor->resolution);
    }

    *handle = (sens_ds18b20_handle_t)sensor;
    ESP_LOGI(TAG, "Sensor DS18B20 inicializado correctamente");
    
    return ESP_OK;
}

esp_err_t sens_ds18b20_read_temperature(sens_ds18b20_handle_t handle, float *temperature)
{
    if (handle == NULL || temperature == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    sens_ds18b20_sensor_t *sensor = (sens_ds18b20_sensor_t *)handle;

    // Solicitar conversión de temperatura
    esp_err_t ret = ds18b20_trigger_temperature_conversion(sensor->device_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al iniciar conversión de temperatura");
        return ret;
    }

    // Leer temperatura
    ret = ds18b20_get_temperature(sensor->device_handle, temperature);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al leer temperatura");
        return ret;
    }

    ESP_LOGD(TAG, "Temperatura leída: %.2f °C", *temperature);
    return ESP_OK;
}

esp_err_t sens_ds18b20_get_device_count(sens_ds18b20_handle_t handle, uint8_t *device_count)
{
    if (handle == NULL || device_count == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    sens_ds18b20_sensor_t *sensor = (sens_ds18b20_sensor_t *)handle;
    *device_count = sensor->device_count;
    
    return ESP_OK;
}

esp_err_t sens_ds18b20_read_temperature_by_index(sens_ds18b20_handle_t handle, 
                                                 uint8_t device_index, 
                                                 float *temperature)
{
    if (handle == NULL || temperature == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    sens_ds18b20_sensor_t *sensor = (sens_ds18b20_sensor_t *)handle;

    if (device_index >= sensor->device_count) {
        ESP_LOGE(TAG, "Índice de dispositivo inválido: %d", device_index);
        return ESP_ERR_NOT_FOUND;
    }

    // Solicitar conversión de temperatura
    esp_err_t ret = ds18b20_trigger_temperature_conversion(sensor->device_handles[device_index]);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al iniciar conversión de temperatura");
        return ret;
    }

    // Leer temperatura
    ret = ds18b20_get_temperature(sensor->device_handles[device_index], temperature);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al leer temperatura del dispositivo %d", device_index);
        return ret;
    }

    return ret;
}

esp_err_t sens_ds18b20_set_resolution(sens_ds18b20_handle_t handle, uint8_t resolution)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (resolution < 9 || resolution > 12) {
        ESP_LOGE(TAG, "Resolución inválida: %d", resolution);
        return ESP_ERR_INVALID_ARG;
    }

    sens_ds18b20_sensor_t *sensor = (sens_ds18b20_sensor_t *)handle;
    
    // Configurar resolución para todos los dispositivos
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

esp_err_t sens_ds18b20_deinit(sens_ds18b20_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    sens_ds18b20_sensor_t *sensor = (sens_ds18b20_sensor_t *)handle;

    // Liberar todos los dispositivos DS18B20
    for (int i = 0; i < sensor->device_count; i++) {
        if (sensor->device_handles[i]) {
            ds18b20_del_device(sensor->device_handles[i]);
        }
    }

    // Liberar bus OneWire
    if (sensor->bus_handle) {
        onewire_bus_del(sensor->bus_handle);
    }

    // Liberar estructura
    free(sensor);

    ESP_LOGI(TAG, "Sensor DS18B20 desinicializado");
    return ESP_OK;
}

// Variables estáticas para las tasks
static sens_ds18b20_handle_t g_sensor_handle = NULL;
static gpio_num_t g_sensor_gpio = GPIO_NUM_4;
static uint8_t g_sensor_resolution = 12;

void task_sens_ds18b20_init(void *pvParameters)
{
    ESP_LOGI(TAG, "Inicializando sensor DS18B20...");
    
    // Configuración del sensor
    sens_ds18b20_config_t config = {
        .gpio_pin = g_sensor_gpio,
        .resolution = g_sensor_resolution
    };
    
    // Inicializar sensor
    esp_err_t ret = sens_ds18b20_init(&config, &g_sensor_handle);
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Sensor DS18B20 inicializado correctamente");
        
        // Obtener número de dispositivos
        uint8_t device_count = 0;
        sens_ds18b20_get_device_count(g_sensor_handle, &device_count);
        ESP_LOGI(TAG, "Dispositivos encontrados: %d", device_count);
        
        // Dar el semáforo indicando que el sensor está listo
        if (sensor_ready_sem != NULL) {
            xSemaphoreGive(sensor_ready_sem);
        }
    } else {
        ESP_LOGE(TAG, "Error al inicializar sensor: %s", esp_err_to_name(ret));
        g_sensor_handle = NULL;
    }
    
    // Task se auto-elimina
    vTaskDelete(NULL);
}

void task_sens_ds18b20_read(void *pvParameters)
{
    float temperature = 0.0f;
    
    ESP_LOGI(TAG, "Task de lectura de temperatura iniciada");
    
    // ESPERAR a que el sensor esté inicializado usando el semáforo
    if (sensor_ready_sem != NULL) {
        ESP_LOGI(TAG, "Esperando inicialización del sensor...");
        if (xSemaphoreTake(sensor_ready_sem, pdMS_TO_TICKS(10000)) == pdTRUE) {
            ESP_LOGI(TAG, "Sensor inicializado, comenzando lecturas...");
        } else {
            ESP_LOGE(TAG, "Timeout esperando inicialización del sensor");
            vTaskDelete(NULL);
            return;
        }
    }
    
    while (1) {
        if (g_sensor_handle != NULL) {
            esp_err_t ret = sens_ds18b20_read_temperature(g_sensor_handle, &temperature);
            
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "Temperatura: %.2f °C", temperature);
            } else {
                ESP_LOGE(TAG, "Error al leer temperatura: %s", esp_err_to_name(ret));
                
                // Si hay error de comunicación, reintentar inicialización después de un tiempo
                if (ret == ESP_ERR_TIMEOUT || ret == ESP_FAIL) {
                    ESP_LOGW(TAG, "Reintentando en 5 segundos...");
                    vTaskDelay(pdMS_TO_TICKS(5000));
                }
            }
        } else {
            ESP_LOGE(TAG, "Sensor no inicializado");
        }
        
        // Esperar 2 segundos antes de la próxima lectura
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

void sens_ds18b20_set_config(gpio_num_t gpio_pin, uint8_t resolution)
{
    g_sensor_gpio = gpio_pin;
    g_sensor_resolution = resolution;
}

float sens_ds18b20_get_last_temperature(void)
{
    float temperature = 0.0f;
    
    if (g_sensor_handle != NULL) {
        sens_ds18b20_read_temperature(g_sensor_handle, &temperature);
    }
    
    return temperature;
}