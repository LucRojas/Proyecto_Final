/**
 * @file srv_wifi.h
 * @brief Conectividad WiFi con auto-aprovisionamiento por portal cautivo.
 *
 * El equipo no tiene botón de configuración: si no hay redes guardadas, o ninguna
 * responde, levanta su propio Access Point con el portal (srv_portal) donde se cargan
 * las credenciales. Desde el AP reintenta cada 60 s volver a una red conocida.
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#ifndef SRV_WIFI_H
#define SRV_WIFI_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "srv_wifi_redes.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estado de la conectividad WiFi.
 */
typedef enum {
    SRV_WIFI_DESCONECTADO = 0,
    SRV_WIFI_CONECTANDO,
    SRV_WIFI_CONECTADO,
    SRV_WIFI_APROVISIONANDO, /**< Modo AP + portal cautivo activo. */
} srv_wifi_estado_t;

/**
 * @brief Aviso de cambio de estado. Se ejecuta en el contexto del event loop de WiFi
 *        (o de quien llamó a srv_wifi_iniciar): debe ser breve y no bloquear.
 */
typedef void (*srv_wifi_cb_t)(srv_wifi_estado_t estado);

#define SRV_WIFI_ESCANEO_MAX 20 /* redes distintas que se conservan del último escaneo */

/**
 * @brief Red encontrada en el último escaneo.
 */
typedef struct {
    char ssid[SRV_WIFI_SSID_MAX_LEN + 1];
    int8_t rssi;
    bool segura;
} srv_wifi_ap_t;

/**
 * @brief Inicializa netif y el stack WiFi y arranca la conexión (la NVS debe estar inicializada).
 *
 * Con redes guardadas intenta conectarse como estación (STA), por orden de señal;
 * sin redes, o si ninguna responde, pasa a aprovisionamiento.
 *
 * @param al_cambiar Callback de cambio de estado (puede ser NULL).
 */
esp_err_t srv_wifi_iniciar(srv_wifi_cb_t al_cambiar);

/**
 * @brief Estado actual (consulta no bloqueante).
 */
srv_wifi_estado_t srv_wifi_estado(void);

/**
 * @brief RSSI (dBm) del AP al que está asociada la estación.
 * @return ESP_OK si hay conexión y la lectura fue correcta.
 */
esp_err_t srv_wifi_rssi(int8_t *rssi);

/**
 * @brief Ahorro de energía de la estación.
 *
 * Normal: modem-sleep mínimo (despierta en cada DTIM). Bajo consumo: modem-sleep máximo
 * (despierta cada WIFI_INTERVALO_ESCUCHA beacons). La conexión se mantiene en ambos casos.
 * Puede llamarse antes de srv_wifi_iniciar(): se aplica al iniciar.
 */
void srv_wifi_ahorro_energia(bool bajo_consumo);

/**
 * @brief Inicia un escaneo asincrónico (si no hay uno en curso). Lo usa el portal.
 */
void srv_wifi_escanear(void);

/**
 * @brief Copia las redes del último escaneo, ordenadas por RSSI. Lo usa el portal.
 * @param[out] en_curso true si hay un escaneo en curso.
 * @return Cantidad copiada.
 */
uint8_t srv_wifi_escaneo_copiar(srv_wifi_ap_t *aps, uint8_t max, bool *en_curso);

#ifdef __cplusplus
}
#endif

#endif /* SRV_WIFI_H */
