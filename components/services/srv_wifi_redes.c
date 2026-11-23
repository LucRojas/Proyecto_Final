/**
 * @file srv_wifi_redes.c
 * @brief Implementación de la lista de redes WiFi guardadas.
 *
 * Se persiste como un único blob con las redes en orden (arreglo de red_t).
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#include "srv_wifi_redes.h"

#include <string.h>

#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define REDES_NVS_NAMESPACE "wifi_cfg"
#define REDES_NVS_CLAVE     "nets"

typedef struct {
    char ssid[SRV_WIFI_SSID_MAX_LEN + 1];
    char clave[SRV_WIFI_CLAVE_MAX_LEN + 1];
} red_t;

static red_t s_redes[SRV_WIFI_REDES_MAX];
static uint8_t s_redes_n = 0;
static SemaphoreHandle_t s_mutex = NULL;

/* Las funciones static se llaman con el mutex tomado. */

static esp_err_t redes_persistir(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(REDES_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }

    if (s_redes_n > 0) {
        err = nvs_set_blob(h, REDES_NVS_CLAVE, s_redes, s_redes_n * sizeof(red_t));
    } else {
        err = nvs_erase_key(h, REDES_NVS_CLAVE);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }

    nvs_close(h);
    return err;
}

static int redes_buscar(const char *ssid)
{
    for (uint8_t i = 0; i < s_redes_n; i++) {
        if (strcmp(s_redes[i].ssid, ssid) == 0) {
            return i;
        }
    }
    return -1;
}

static void redes_quitar(int idx)
{
    memmove(&s_redes[idx], &s_redes[idx + 1], (s_redes_n - idx - 1) * sizeof(red_t));
    s_redes_n--;
}

static void redes_insertar_primera(const red_t *red)
{
    if (s_redes_n == SRV_WIFI_REDES_MAX) {
        s_redes_n--;
    }
    memmove(&s_redes[1], &s_redes[0], s_redes_n * sizeof(red_t));
    s_redes[0] = *red;
    s_redes_n++;
}

esp_err_t srv_wifi_redes_iniciar(void)
{
    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    s_redes_n = 0;
    nvs_handle_t h;
    if (nvs_open(REDES_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return ESP_OK; /* sin redes guardadas */
    }
    size_t len = sizeof(s_redes);
    if (nvs_get_blob(h, REDES_NVS_CLAVE, s_redes, &len) == ESP_OK && len % sizeof(red_t) == 0) {
        s_redes_n = len / sizeof(red_t);
    }
    nvs_close(h);
    return ESP_OK;
}

uint8_t srv_wifi_redes_cantidad(void)
{
    return s_redes_n;
}

int srv_wifi_redes_buscar(const char *ssid)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    int idx = redes_buscar(ssid);
    xSemaphoreGive(s_mutex);
    return idx;
}

bool srv_wifi_redes_leer(uint8_t idx, char ssid[SRV_WIFI_SSID_MAX_LEN + 1], char clave[SRV_WIFI_CLAVE_MAX_LEN + 1])
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    bool ok = idx < s_redes_n;
    if (ok) {
        strlcpy(ssid, s_redes[idx].ssid, SRV_WIFI_SSID_MAX_LEN + 1);
        strlcpy(clave, s_redes[idx].clave, SRV_WIFI_CLAVE_MAX_LEN + 1);
    }
    xSemaphoreGive(s_mutex);
    return ok;
}

uint8_t srv_wifi_redes_listar(char ssids[][SRV_WIFI_SSID_MAX_LEN + 1], uint8_t max)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    uint8_t n = (s_redes_n < max) ? s_redes_n : max;
    for (uint8_t i = 0; i < n; i++) {
        strlcpy(ssids[i], s_redes[i].ssid, SRV_WIFI_SSID_MAX_LEN + 1);
    }
    xSemaphoreGive(s_mutex);
    return n;
}

esp_err_t srv_wifi_redes_agregar(const char *ssid, const char *clave)
{
    red_t red = { 0 };
    strlcpy(red.ssid, ssid, sizeof(red.ssid));
    strlcpy(red.clave, clave, sizeof(red.clave));

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    int idx = redes_buscar(ssid);
    if (idx >= 0) {
        redes_quitar(idx);
    }
    redes_insertar_primera(&red);
    esp_err_t err = redes_persistir();
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t srv_wifi_redes_olvidar(const char *ssid)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    int idx = redes_buscar(ssid);
    esp_err_t err = ESP_ERR_NOT_FOUND;
    if (idx >= 0) {
        redes_quitar(idx);
        err = redes_persistir();
    }
    xSemaphoreGive(s_mutex);
    return err;
}

void srv_wifi_redes_promover(uint8_t idx)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (idx > 0 && idx < s_redes_n) {
        red_t red = s_redes[idx];
        redes_quitar(idx);
        redes_insertar_primera(&red);
        redes_persistir();
    }
    xSemaphoreGive(s_mutex);
}
