/**
 * @file srv_hora.h
 * @brief Hora Unix por SNTP.
 *
 * Las mediciones se marcan con esp_timer (monotónico, no salta al sincronizar) y se pasan a
 * hora Unix recién al publicarlas.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef SRV_HORA_H
#define SRV_HORA_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Arranca SNTP la primera vez que se llama (después resincroniza solo). Requiere IP.
 */
void srv_hora_iniciar(void);

/**
 * @brief Pasa un instante de esp_timer (us) a ms desde la época Unix (UTC).
 * @return false si la hora todavía no está sincronizada.
 */
bool srv_hora_unix_ms(int64_t t_us, int64_t *unix_ms);

#endif /* SRV_HORA_H */
