/**
 * @file cal_nvs.c
 * @brief Registros de calibración en NVS.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "cal_nvs.h"
#include "nvs.h"
#include "esp_log.h"

#include <stdint.h>
#include <string.h>

#define CAL_NVS_NAMESPACE "sensor_cal"
#define CAL_NVS_REG_MAX   64 /* bytes; el registro más grande es el de pH (32 B) */

static const char *TAG = "CAL_NVS";

static void cal_nvs_cargar_registro(nvs_handle_t h, cal_nvs_registro_t *r)
{
    r->valores_fabrica(r->reg);
    r->calibrado = false;

    uint8_t buf[CAL_NVS_REG_MAX];
    if (r->tam > sizeof(buf)) {
        ESP_LOGE(TAG, "Calibracion '%s': registro de %u bytes mayor que el buffer", r->clave,
                 (unsigned)r->tam);
        return;
    }
    size_t len = sizeof(buf);
    esp_err_t ret = nvs_get_blob(h, r->clave, buf, &len);
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Calibracion '%s': sin calibrar, valores de fabrica", r->clave);
        return;
    }
    if (ret != ESP_OK || len != r->tam) {
        ESP_LOGE(TAG, "Calibracion '%s': registro invalido (%s, %u bytes), valores de fabrica", r->clave,
                 esp_err_to_name(ret), (unsigned)len);
        return;
    }
    if (!r->valido(buf)) {
        ESP_LOGE(TAG, "Calibracion '%s': constantes fuera de los limites, valores de fabrica", r->clave);
        return;
    }
    memcpy(r->reg, buf, r->tam);
    r->calibrado = true;
}

void cal_nvs_cargar(cal_nvs_registro_t *regs, size_t n)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo abrir NVS '%s': %s", CAL_NVS_NAMESPACE, esp_err_to_name(ret));
        for (size_t i = 0; i < n; i++) {
            regs[i].valores_fabrica(regs[i].reg);
            regs[i].calibrado = false;
        }
        return;
    }
    for (size_t i = 0; i < n; i++) {
        cal_nvs_cargar_registro(h, &regs[i]);
    }
    nvs_close(h);
}

esp_err_t cal_nvs_guardar(cal_nvs_registro_t *r, const void *nuevo)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = nvs_set_blob(h, r->clave, nuevo, r->tam);
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Calibracion '%s': error al guardar en NVS: %s", r->clave, esp_err_to_name(ret));
        return ret;
    }
    memcpy(r->reg, nuevo, r->tam);
    r->calibrado = true;
    return ESP_OK;
}

esp_err_t cal_nvs_borrar(cal_nvs_registro_t *r)
{
    r->valores_fabrica(r->reg);
    r->calibrado = false;

    nvs_handle_t h;
    esp_err_t ret = nvs_open(CAL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = nvs_erase_key(h, r->clave);
        if (ret == ESP_ERR_NVS_NOT_FOUND) {
            ret = ESP_OK;
        }
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Calibracion '%s': error al borrar de NVS: %s", r->clave, esp_err_to_name(ret));
    }
    return ret;
}
