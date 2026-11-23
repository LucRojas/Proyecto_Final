/**
 * @file srv_wifi_redes.h
 * @brief Redes WiFi guardadas en NVS, de la última conectada a la más antigua.
 *
 * Todas las funciones toman un mutex interno: se pueden llamar desde el portal y desde el
 * event loop de WiFi a la vez.
 *
 * @author Luciano Rojas
 * @date 2026-08
 */

#ifndef SRV_WIFI_REDES_H
#define SRV_WIFI_REDES_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define SRV_WIFI_REDES_MAX     5
#define SRV_WIFI_SSID_MAX_LEN  32 /* IEEE 802.11 */
#define SRV_WIFI_CLAVE_MAX_LEN 64 /* WPA2-PSK */

/**
 * @brief Carga la lista desde la NVS (namespace "wifi_cfg", clave "nets").
 */
esp_err_t srv_wifi_redes_iniciar(void);

uint8_t srv_wifi_redes_cantidad(void);

/**
 * @return Índice de la red, o -1 si no está guardada.
 */
int srv_wifi_redes_buscar(const char *ssid);

/**
 * @return false si idx está fuera de la lista.
 */
bool srv_wifi_redes_leer(uint8_t idx, char ssid[SRV_WIFI_SSID_MAX_LEN + 1],
                         char clave[SRV_WIFI_CLAVE_MAX_LEN + 1]);

/**
 * @brief Copia los SSID guardados, sin las claves.
 * @return Cantidad copiada.
 */
uint8_t srv_wifi_redes_listar(char ssids[][SRV_WIFI_SSID_MAX_LEN + 1], uint8_t max);

/**
 * @brief Guarda la red primera en la lista. Si ya existía se reemplaza; si la lista está llena
 *        se pierde la más antigua.
 */
esp_err_t srv_wifi_redes_agregar(const char *ssid, const char *clave);

/**
 * @return ESP_ERR_NOT_FOUND si no estaba guardada.
 */
esp_err_t srv_wifi_redes_olvidar(const char *ssid);

/**
 * @brief Pasa la red idx al principio de la lista (se llama al conectarse con ella).
 */
void srv_wifi_redes_promover(uint8_t idx);

#endif /* SRV_WIFI_REDES_H */
