/**
 * @file srv_wifi.h
 * @brief WiFi con auto-aprovisionamiento por portal cautivo.
 *
 * El equipo no tiene botón de configuración: si no hay redes guardadas o ninguna responde,
 * levanta su propio AP con el portal (srv_portal). Desde el AP reintenta cada 60 s volver a
 * una red conocida.
 *
 * @author Luciano Rojas
 * @date 2026-08
 */

#ifndef SRV_WIFI_H
#define SRV_WIFI_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "srv_wifi_redes.h"

typedef enum {
    SRV_WIFI_DESCONECTADO = 0,
    SRV_WIFI_CONECTANDO,
    SRV_WIFI_CONECTADO,
    SRV_WIFI_APROVISIONANDO, /* AP + portal activos */
} srv_wifi_estado_t;

/* Corre en el event loop de WiFi: tiene que ser breve y no bloquear. */
typedef void (*srv_wifi_cb_t)(srv_wifi_estado_t estado);

#define SRV_WIFI_ESCANEO_MAX 20

typedef struct {
    char ssid[SRV_WIFI_SSID_MAX_LEN + 1];
    int8_t rssi;
    bool segura;
} srv_wifi_ap_t;

/**
 * @brief Inicia el stack WiFi y arranca la conexión. La NVS tiene que estar inicializada.
 *
 * Con redes guardadas prueba primero las visibles, de mayor a menor RSSI; si ninguna conecta,
 * pasa a aprovisionamiento.
 *
 * @param al_cambiar Aviso de cambio de estado (puede ser NULL).
 */
esp_err_t srv_wifi_iniciar(srv_wifi_cb_t al_cambiar);

srv_wifi_estado_t srv_wifi_estado(void);

/**
 * @return ESP_ERR_INVALID_STATE si no hay conexión.
 */
esp_err_t srv_wifi_rssi(int8_t *rssi);

/**
 * @brief Normal: modem-sleep mínimo (despierta en cada DTIM). Bajo consumo: modem-sleep máximo
 *        (cada 3 beacons). Si se llama antes de srv_wifi_iniciar() se aplica al iniciar.
 */
void srv_wifi_ahorro_energia(bool bajo_consumo);

/* Para el portal. */
void srv_wifi_escanear(void);
uint8_t srv_wifi_escaneo_copiar(srv_wifi_ap_t *aps, uint8_t max, bool *en_curso);

#endif /* SRV_WIFI_H */
