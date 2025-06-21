#include <stdio.h>
#include "esp_partition.h"
#include "esp_log.h"
#include "esp_crc.h"
#include "nvs_flash.h"

#define TAG "STORAGE"

// Estructura de ejemplo
typedef struct {
    uint32_t crc;
    char     device_name[32];
    float    calibration;
} my_data_t;

void app_main(void) {
    // Inicializar NVS (opcional, pero recomendado)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 1. Obtener la partición "my_storage"
    const esp_partition_t *partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA,
        ESP_PARTITION_SUBTYPE_ANY,
        "storage"
    );
    if (!partition) {
        ESP_LOGE(TAG, "¡Partición no encontrada!");
        return;
    }

    // 2. Ejemplo: Guardar datos
    my_data_t data_to_save = {
        .device_name = "ESP32-Pro",
        .calibration = 3.14f
    };
    data_to_save.crc = esp_crc32_le(0, (uint8_t*)&data_to_save, sizeof(data_to_save) - sizeof(uint32_t));

    // Borrar antes de escribir (opcional)
    ESP_ERROR_CHECK(esp_partition_erase_range(partition, 0, partition->size));

    // Escribir datos
    ESP_ERROR_CHECK(esp_partition_write(partition, 0, &data_to_save, sizeof(data_to_save)));
    ESP_LOGI(TAG, "Datos guardados correctamente.");

    // 3. Ejemplo: Leer datos
    my_data_t loaded_data;
    ESP_ERROR_CHECK(esp_partition_read(partition, 0, &loaded_data, sizeof(loaded_data)));

    // Verificar CRC
    uint32_t saved_crc = loaded_data.crc;
    loaded_data.crc = 0;
    if (esp_crc32_le(0, (uint8_t*)&loaded_data, sizeof(loaded_data) - sizeof(uint32_t)) != saved_crc) {
        ESP_LOGE(TAG, "¡Error: Datos corruptos!");
    } else {
        ESP_LOGI(TAG, "Datos leídos: Name=%s, Calib=%.2f", loaded_data.device_name, loaded_data.calibration);
    }
}