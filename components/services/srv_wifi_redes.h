/**
 * @file srv_wifi_redes.h
 * @brief Redes WiFi guardadas en NVS, ordenadas de la última conectada a la más antigua.
 *
 * Todas las funciones son seguras entre tareas (mutex interno).
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#ifndef SRV_WIFI_REDES_H
#define SRV_WIFI_REDES_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SRV_WIFI_REDES_MAX      5
#define SRV_WIFI_SSID_MAX_LEN   32 /* IEEE 802.11 */
#define SRV_WIFI_CLAVE_MAX_LEN  64 /* WPA2-PSK */

/**
 * @brief Crea el mutex y carga la lista desde la NVS (namespace "wifi_cfg", clave "nets").
 */
esp_err_t srv_wifi_redes_iniciar(void);

/**
 * @brief Cantidad de redes guardadas.
 */
uint8_t srv_wifi_redes_cantidad(void);

/**
 * @brief Índice de la red con ese SSID, o -1 si no está guardada.
 */
int srv_wifi_redes_buscar(const char *ssid);

/**
 * @brief Copia SSID y clave de la red idx.
 * @return false si idx está fuera de la lista.
 */
bool srv_wifi_redes_leer(uint8_t idx, char ssid[SRV_WIFI_SSID_MAX_LEN + 1], char clave[SRV_WIFI_CLAVE_MAX_LEN + 1]);

/**
 * @brief Copia los SSID guardados (sin las claves), en orden.
 * @return Cantidad copiada.
 */
uint8_t srv_wifi_redes_listar(char ssids[][SRV_WIFI_SSID_MAX_LEN + 1], uint8_t max);

/**
 * @brief Guarda una red al principio de la lista (si existía se reemplaza; si la lista está
 *        llena se descarta la más antigua) y persiste.
 */
esp_err_t srv_wifi_redes_agregar(const char *ssid, const char *clave);

/**
 * @brief Borra la red y persiste.
 * @return ESP_ERR_NOT_FOUND si no estaba guardada.
 */
esp_err_t srv_wifi_redes_olvidar(const char *ssid);

/**
 * @brief Mueve la red idx al principio de la lista (la última con la que se conectó) y persiste.
 */
void srv_wifi_redes_promover(uint8_t idx);

#ifdef __cplusplus
}
#endif

#endif /* SRV_WIFI_REDES_H */
