/**
 * @file sens_ds18b20.h
 * @brief Driver para sensor de temperatura DS18B20
 * @author Tu nombre
 * @date 2025
 */

#ifndef SENS_DS18B20_H
#define SENS_DS18B20_H

#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estructura de configuración del sensor DS18B20
 */
typedef struct {
    gpio_num_t gpio_pin;           ///< Pin GPIO para el bus OneWire
    uint32_t resolution;           ///< Resolución: 9, 10, 11 o 12 bits
} sens_ds18b20_config_t;

/**
 * @brief Handle del sensor DS18B20
 */
typedef void* sens_ds18b20_handle_t;

/**
 * @brief Inicializa el sensor DS18B20
 * 
 * @param config Configuración del sensor
 * @param handle Puntero donde se almacenará el handle del sensor
 * @return esp_err_t 
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Argumentos inválidos
 *         - ESP_ERR_NO_MEM: Sin memoria disponible
 *         - ESP_FAIL: Error al inicializar
 */
esp_err_t sens_ds18b20_init(const sens_ds18b20_config_t *config, sens_ds18b20_handle_t *handle);

/**
 * @brief Lee la temperatura del sensor
 * 
 * @param handle Handle del sensor
 * @param temperature Puntero donde se almacenará la temperatura en °C
 * @return esp_err_t 
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Handle inválido
 *         - ESP_ERR_TIMEOUT: Timeout esperando respuesta
 *         - ESP_FAIL: Error de lectura
 */
esp_err_t sens_ds18b20_read_temperature(sens_ds18b20_handle_t handle, float *temperature);

/**
 * @brief Obtiene el número de dispositivos DS18B20 en el bus
 * 
 * @param handle Handle del sensor
 * @param device_count Puntero donde se almacenará el conteo
 * @return esp_err_t 
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Argumentos inválidos
 */
esp_err_t sens_ds18b20_get_device_count(sens_ds18b20_handle_t handle, uint8_t *device_count);

/**
 * @brief Lee temperatura de un dispositivo específico por índice
 * 
 * @param handle Handle del sensor
 * @param device_index Índice del dispositivo (0 a n-1)
 * @param temperature Puntero donde se almacenará la temperatura
 * @return esp_err_t 
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Argumentos inválidos
 *         - ESP_ERR_NOT_FOUND: Dispositivo no encontrado
 */
esp_err_t sens_ds18b20_read_temperature_by_index(sens_ds18b20_handle_t handle, 
                                                 uint8_t device_index, 
                                                 float *temperature);

/**
 * @brief Establece la resolución del sensor
 * 
 * @param handle Handle del sensor
 * @param resolution Resolución en bits (9, 10, 11 o 12)
 * @return esp_err_t 
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Resolución inválida
 */
esp_err_t sens_ds18b20_set_resolution(sens_ds18b20_handle_t handle, uint8_t resolution);

/**
 * @brief Libera recursos del sensor
 * 
 * @param handle Handle del sensor a liberar
 * @return esp_err_t 
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Handle inválido
 */
esp_err_t sens_ds18b20_deinit(sens_ds18b20_handle_t handle);

/**
 * @brief Configura parámetros del sensor antes de inicializar
 * 
 * @param gpio_pin Pin GPIO del sensor
 * @param resolution Resolución en bits (9-12)
 */
void sens_ds18b20_set_config(gpio_num_t gpio_pin, uint8_t resolution);

/**
 * @brief Task de inicialización del sensor DS18B20 (se auto-elimina)
 * 
 * Uso: xTaskCreate(task_sens_ds18b20_init, "ds18b20_init", 3072, NULL, 5, NULL);
 * 
 * @param pvParameters No se usa (NULL)
 */
void task_sens_ds18b20_init(void *pvParameters);

/**
 * @brief Task de lectura periódica de temperatura
 * 
 * Lee la temperatura cada 2 segundos y la muestra por consola.
 * Uso: xTaskCreate(task_sens_ds18b20_read, "ds18b20_read", 3072, NULL, 5, NULL);
 * 
 * @param pvParameters No se usa (NULL)
 */
void task_sens_ds18b20_read(void *pvParameters);

/**
 * @brief Obtiene la última temperatura leída
 * 
 * @return float Temperatura en °C (0.0 si hay error o no está inicializado)
 */
float sens_ds18b20_get_last_temperature(void);

#ifdef __cplusplus
}
#endif

#endif // SENS_DS18B20_H