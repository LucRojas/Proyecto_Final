/**
 * @file drv_flash.h
 * @brief Driver de bajo nivel para operaciones de memoria flash.
 *
 * Este módulo proporciona funciones para inicializar, leer,
 * escribir y borrar datos en la memoria flash del ESP32.
 *
 * @author Luciano Rojas
 * @date 2025-06-21
 */

#pragma once

#ifndef DRV_FLASH_H
#define DRV_FLASH_H

// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

// --------------------------------------------------------------------------
// Tipos
// --------------------------------------------------------------------------
/**
 * @brief Estructura de datos para almacenar información en flash.
 */
typedef struct {
    uint8_t contador; /**< Contador de eventos o registros */
    uint8_t estado;   /**< Estado asociado al dato */
} flash_data_t;

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicializa el driver de memoria flash.
 *
 * @return ESP_OK si la inicialización fue correcta.
 */
esp_err_t drv_flash_init(void);

/**
 * @brief Escribe datos en la memoria flash.
 *
 * @param offset Desplazamiento dentro de la partición flash.
 * @param data Puntero a los datos a escribir.
 * @param len Longitud de los datos en bytes.
 * @return ESP_OK si la escritura fue correcta.
 */
esp_err_t drv_flash_write(uint32_t offset, const void *data, size_t len);

/**
 * @brief Lee datos desde la memoria flash.
 *
 * @param offset Desplazamiento dentro de la partición flash.
 * @param data Puntero al buffer donde se almacenarán los datos.
 * @param len Longitud de los datos a leer en bytes.
 * @return ESP_OK si la lectura fue correcta.
 */
esp_err_t drv_flash_read(uint32_t offset, void *data, size_t len);

/**
 * @brief Borra un bloque de la memoria flash.
 *
 * @param offset Desplazamiento dentro de la partición flash.
 * @param size Tamaño del bloque a borrar en bytes.
 * @return ESP_OK si el borrado fue correcto.
 */
esp_err_t drv_flash_erase(uint32_t offset, size_t size);

#endif /* DRV_FLASH_H */
