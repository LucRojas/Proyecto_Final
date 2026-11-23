/**
 * @file srv_hora.h
 * @brief Hora del sistema sincronizada por SNTP y conversión de instantes monotónicos a hora Unix.
 *
 * Las mediciones se marcan con esp_timer (monotónico, no salta al sincronizar); la hora
 * Unix se calcula recién al publicarlas.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef SRV_HORA_H
#define SRV_HORA_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Arranca el cliente SNTP (solo la primera vez; luego resincroniza solo).
 *        Llamar con conectividad IP.
 */
void srv_hora_iniciar(void);

/**
 * @brief Convierte un instante de esp_timer (us) a ms desde la época Unix (UTC).
 * @return false si la hora todavía no está sincronizada.
 */
bool srv_hora_unix_ms(int64_t t_us, int64_t *unix_ms);

#ifdef __cplusplus
}
#endif

#endif /* SRV_HORA_H */
