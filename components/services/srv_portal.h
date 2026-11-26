/**
 * @file srv_portal.h
 * @brief Portal web de aprovisionamiento (servidor HTTP del AP).
 *
 * GET  /        página
 * GET  /scan    redes visibles (JSON); con ?refresh lanza un escaneo nuevo
 * GET  /saved   redes guardadas (JSON)
 * POST /save    guarda una red y reinicia
 * POST /forget  olvida una red
 * Cualquier otra ruta redirige a la página: junto con srv_dns dispara el aviso de portal
 * cautivo en el celular.
 *
 * @author Luciano Rojas
 * @date 2026-08
 */

#ifndef SRV_PORTAL_H
#define SRV_PORTAL_H

#include <stdint.h>
#include "esp_err.h"

/**
 * @param ip IP del AP en orden de red (destino de las redirecciones).
 */
esp_err_t srv_portal_iniciar(uint32_t ip);

void srv_portal_detener(void);

#endif /* SRV_PORTAL_H */
