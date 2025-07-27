/**
 * @file drv_flash.h
 * 
 * @brief Interfaz del driver para operaciones de memoria flash.
 *
 * @author Luciano Rojas
 * @date 2025-06-21
 */

#ifndef DRV_FLASH_H
#define DRV_FLASH_H

/*******************************************
 *      INCLUDES
 ******************************************/

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

/*******************************************
 *      DEFINES / TYPES
 ******************************************/

typedef struct {
    uint8_t contador;
    uint8_t estado;
} flash_data_t;

/*******************************************
 *      FUNCIONES
 ******************************************/

esp_err_t drv_flash_init(void);
esp_err_t drv_flash_write(uint32_t offset, const void *data, size_t len);
esp_err_t drv_flash_read(uint32_t offset, void *data, size_t len);
esp_err_t drv_flash_erase(uint32_t offset, size_t size);

#endif // DRV_FLASH_H