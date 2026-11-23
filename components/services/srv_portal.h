/**
 * @file srv_portal.h
 * @brief Portal web de aprovisionamiento (servidor HTTP del AP).
 *
 * Rutas: GET / (página), GET /scan[?refresh] (redes visibles, JSON), GET /saved (redes
 * guardadas, JSON), POST /save (agrega una red y reinicia), POST /forget (olvida una red).
 * Cualquier otra ruta redirige a la página: es lo que dispara el aviso de portal cautivo
 * en los celulares, junto con srv_dns.
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#ifndef SRV_PORTAL_H
#define SRV_PORTAL_H

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicia el servidor HTTP (si no estaba iniciado).
 * @param ip IP del AP (orden de red), destino de las redirecciones.
 */
esp_err_t srv_portal_iniciar(uint32_t ip);

/**
 * @brief Detiene el servidor HTTP.
 */
void srv_portal_detener(void);

#ifdef __cplusplus
}
#endif

#endif /* SRV_PORTAL_H */
