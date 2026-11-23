/**
 * @file drv_flash.c
 * @brief Implementación del driver para operaciones de memoria flash.
 *
 * Este archivo implementa las funciones y tipos para interactuar con
 * la memoria flash.
 * 
 * @author Luciano Rojas
 * @date 21/06/2025
 */

#include "drv_flash.h"
#include "esp_partition.h"
#include "esp_log.h"
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#define SECTOR_SIZE 4096

static const char *TAG = "DRV_FLASH";
static const esp_partition_t *storage_partition = NULL;

esp_err_t drv_flash_init(void) {
    storage_partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "storage");
    if (!storage_partition) {
        ESP_LOGE(TAG, "No se encontró la partición 'storage'");
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "Partición 'storage' lista, tamaño: %" PRIu32 " bytes", storage_partition->size);
    return ESP_OK;
}

esp_err_t drv_flash_write(uint32_t offset, const void *data, size_t len) {
    if (!storage_partition || !data || (offset + len > storage_partition->size)) {
        return ESP_ERR_INVALID_ARG;
    }

    // Calcular inicio del sector
    uint32_t sector_start = offset & ~(SECTOR_SIZE - 1);
    size_t sector_offset = offset - sector_start;
    if (sector_offset + len > SECTOR_SIZE) {
        return ESP_ERR_INVALID_SIZE; /* la escritura no puede cruzar el límite de sector */
    }

    // Leer sector completo a RAM
    uint8_t *sector_buf = malloc(SECTOR_SIZE);
    if (!sector_buf) return ESP_ERR_NO_MEM;

    esp_err_t err = esp_partition_read(storage_partition, sector_start, sector_buf, SECTOR_SIZE);
    if (err != ESP_OK) {
        free(sector_buf);
        return err;
    }

    // Copiar los nuevos datos al buffer
    memcpy(sector_buf + sector_offset, data, len);

    // Borrar sector
    err = esp_partition_erase_range(storage_partition, sector_start, SECTOR_SIZE);
    if (err != ESP_OK) {
        free(sector_buf);
        return err;
    }

    // Escribir el buffer completo
    err = esp_partition_write(storage_partition, sector_start, sector_buf, SECTOR_SIZE);

    free(sector_buf);
    return err;
}

esp_err_t drv_flash_read(uint32_t offset, void *data, size_t len) {
    if (!storage_partition || !data || offset + len > storage_partition->size) {
        return ESP_ERR_INVALID_ARG;
    }
    return esp_partition_read(storage_partition, offset, data, len);
}

esp_err_t drv_flash_erase(uint32_t offset, size_t size) {
    if (!storage_partition || offset + size > storage_partition->size) {
        return ESP_ERR_INVALID_ARG;
    }
    return esp_partition_erase_range(storage_partition, offset, size);
}
