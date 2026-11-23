/**
 * @file drv_i2c.h
 * @brief Driver para la configuración y manejo del bus I2C (ESP-IDF v5.x).
 *
 * Este módulo inicializa y gestiona el bus I2C, ofreciendo funciones
 * de lectura y escritura para otros dispositivos (ej. sensores, displays).
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#ifndef DRV_I2C_H
#define DRV_I2C_H
// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

// --------------------------------------------------------------------------
// Definiciones
// --------------------------------------------------------------------------

#define I2C_MASTER_PORT     I2C_NUM_0
#define I2C_MASTER_SDA_IO   GPIO_NUM_21
#define I2C_MASTER_SCL_IO   GPIO_NUM_22
#define I2C_MASTER_FREQ_HZ  400000  // 400kHz (Fast Mode, soportado por ADS1115 y SSD1306)
#define I2C_MASTER_TIMEOUT_MS 100  // Timeout de transacción (espera del bus + transferencia)

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicializa el bus I2C en modo master.
 *
 * @return esp_err_t ESP_OK si la inicialización fue exitosa.
 */
esp_err_t drv_i2c_init(void);

/**
 * @brief Escribe datos a un dispositivo en el bus I2C.
 *
 * @param addr Dirección de 7 bits del dispositivo.
 * @param data Puntero al buffer de datos a enviar.
 * @param len  Cantidad de bytes a enviar.
 * @return esp_err_t ESP_OK en éxito, error de lo contrario.
 */
esp_err_t drv_i2c_write(uint8_t addr, const uint8_t *data, size_t len);

/**
 * @brief Lee datos desde un dispositivo en el bus I2C.
 *
 * @param addr Dirección de 7 bits del dispositivo.
 * @param data Puntero al buffer donde se almacenarán los datos leídos.
 * @param len  Cantidad de bytes a leer.
 * @return esp_err_t ESP_OK en éxito, error de lo contrario.
 */
esp_err_t drv_i2c_read(uint8_t addr, uint8_t *data, size_t len);

/**
 * @brief Escribe y luego lee en una misma transacción (útil para registros).
 *
 * @param addr Dirección de 7 bits del dispositivo.
 * @param reg  Registro inicial a leer.
 * @param data Buffer para los datos leídos.
 * @param len  Cantidad de bytes a leer.
 * @return esp_err_t ESP_OK en éxito, error de lo contrario.
 */
esp_err_t drv_i2c_write_read(uint8_t addr, uint8_t reg, uint8_t *data, size_t len);

/**
 * @brief Verifica que un dispositivo responda (ACK) en la dirección indicada.
 *
 * @param addr Dirección de 7 bits del dispositivo.
 * @return esp_err_t ESP_OK si respondió, ESP_ERR_NOT_FOUND si no hubo ACK.
 */
esp_err_t drv_i2c_probe(uint8_t addr);

/**
 * @brief Task de inicializacion i2c.
 * 
 * @param pvParameters Parámetros de la tarea.
 */
void task_drv_i2c_init(void* pvParameters);

#endif