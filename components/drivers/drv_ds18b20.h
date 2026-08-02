/**
 * @file drv_ds18b20.h
 * @brief Driver para sensor de temperatura DS18B20
 */

#ifndef DRV_DS18B20_H
#define DRV_DS18B20_H

#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estructura de configuración del sensor DS18B20
 */
typedef struct {
    gpio_num_t gpio_pin;           ///< Pin GPIO para el bus OneWire
    uint32_t resolution;           ///< Resolución: 9, 10, 11 o 12 bits
} drv_ds18b20_config_t;

/**
 * @brief Handle del sensor DS18B20
 */
typedef void* drv_ds18b20_handle_t;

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
esp_err_t drv_ds18b20_init(const drv_ds18b20_config_t *config, drv_ds18b20_handle_t *handle);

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
esp_err_t drv_ds18b20_read_temperature(drv_ds18b20_handle_t handle, float *temperature);

/**
 * @brief Obtiene el número de dispositivos DS18B20 en el bus
 *
 * @param handle Handle del sensor
 * @param device_count Puntero donde se almacenará el conteo
 * @return esp_err_t
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Argumentos inválidos
 */
esp_err_t drv_ds18b20_get_device_count(drv_ds18b20_handle_t handle, uint8_t *device_count);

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
esp_err_t drv_ds18b20_read_temperature_by_index(drv_ds18b20_handle_t handle,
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
esp_err_t drv_ds18b20_set_resolution(drv_ds18b20_handle_t handle, uint8_t resolution);

/**
 * @brief Libera recursos del sensor
 *
 * @param handle Handle del sensor a liberar
 * @return esp_err_t
 *         - ESP_OK: Éxito
 *         - ESP_ERR_INVALID_ARG: Handle inválido
 */
esp_err_t drv_ds18b20_deinit(drv_ds18b20_handle_t handle);

#ifdef __cplusplus
}
#endif

#endif // DRV_DS18B20_H
