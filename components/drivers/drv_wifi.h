/**
 * @file drv_wifi.h
 * @brief Driver de conectividad WiFi con auto-aprovisionamiento por portal cautivo.
 *
 * El dispositivo no cuenta con botón físico de configuración: si no hay
 * credenciales guardadas (o fallan repetidamente), el driver levanta su
 * propio Access Point con un servidor web donde se cargan SSID/password,
 * que quedan persistidas en NVS para los próximos arranques.
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#pragma once

#ifndef DRV_WIFI_H
#define DRV_WIFI_H

// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// --------------------------------------------------------------------------
// Tipos
// --------------------------------------------------------------------------
/**
 * @brief Estado de conectividad WiFi, consultado por polling desde task_connect.
 */
typedef enum {
    DRV_WIFI_STATUS_DESCONECTADO = 0,
    DRV_WIFI_STATUS_CONECTANDO,
    DRV_WIFI_STATUS_CONECTADO,
    DRV_WIFI_STATUS_APROVISIONANDO, /**< Modo AP + portal cautivo activo. */
} drv_wifi_status_t;

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicializa netif y el stack WiFi, y arranca la conexión (la NVS debe estar inicializada).
 *
 * Si hay credenciales guardadas intenta conectarse como estación (STA).
 * Si no las hay, o se agotan los reintentos, levanta un Access Point de
 * aprovisionamiento con un portal web para cargarlas.
 *
 * @return ESP_OK si la inicialización fue correcta.
 */
esp_err_t drv_wifi_init(void);

/**
 * @brief Consulta no bloqueante del estado actual de la conexión WiFi.
 *
 * @return Estado actual (ver drv_wifi_status_t).
 */
drv_wifi_status_t drv_wifi_get_status(void);

/**
 * @brief Lee la intensidad de señal (RSSI) del AP al que está asociada la estación.
 *
 * @param[out] rssi RSSI en dBm.
 * @return ESP_OK si hay conexión y la lectura fue correcta.
 */
esp_err_t drv_wifi_get_rssi(int8_t *rssi);

/**
 * @brief Selecciona el ahorro de energía de la estación.
 *
 * Normal: modem-sleep mínimo (despierta en cada DTIM). Bajo consumo: modem-sleep
 * máximo (despierta cada WIFI_LISTEN_INTERVAL beacons). La conexión se mantiene
 * en ambos casos. Puede llamarse antes de drv_wifi_init(): se aplica al iniciar.
 *
 * @param low_power true para el modo de bajo consumo.
 */
void drv_wifi_set_power_save(bool low_power);

#ifdef __cplusplus
}
#endif

#endif /* DRV_WIFI_H */
