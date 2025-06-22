/**
 * @file drv_flash.h
 * @brief Interfaz del driver para operaciones de memoria flash.
 *
 * Este archivo declara las funciones y tipos para interactuar con la memoria flash.
 * 
 * @author Luciano Rojas
 * @date 21/06/2025
 */

#ifndef DRV_FLASH_H
#define DRV_FLASH_H

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

esp_err_t drv_flash_init(void);
esp_err_t drv_flash_write(uint32_t offset, const void *data, size_t len);
esp_err_t drv_flash_read(uint32_t offset, void *data, size_t len);
esp_err_t drv_flash_erase(uint32_t offset, size_t size);

#endif // DRV_FLASH_H
