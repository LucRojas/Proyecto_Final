/**
 * @file drv_power.h
 * @brief Detección de fuente externa (VCC_DET), control del cargador (CHRG_EN) y bajo consumo.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef DRV_POWER_H
#define DRV_POWER_H

#include <stdbool.h>
#include "esp_err.h"

/* Se ejecuta en contexto de interrupción. */
typedef void (*drv_power_vcc_cb_t)(void);

/**
 * @brief Configura VCC_DET como entrada y CHRG_EN como salida, ya en el nivel que corresponde.
 */
esp_err_t drv_power_init(void);

/**
 * @return true si hay fuente externa.
 */
bool drv_power_vcc_present(void);

void drv_power_charger_enable(bool enable);

/**
 * @brief Instala la interrupción de VCC_DET, que también despierta del light-sleep.
 *
 * Es por nivel y se dispara una sola vez: la ISR la deshabilita, pone CHRG_EN en bajo y llama
 * a cb. Después del antirrebote hay que volver a armarla con drv_power_vcc_irq_arm().
 */
esp_err_t drv_power_vcc_irq_start(drv_power_vcc_cb_t cb);

/**
 * @brief Arma la interrupción para el nivel opuesto al actual.
 */
void drv_power_vcc_irq_arm(bool present);

/**
 * @brief Deshabilita la interrupción y el despertar por VCC_DET mientras dura el antirrebote.
 */
void drv_power_vcc_irq_disarm(void);

/**
 * @brief true: light-sleep automático y escalado de frecuencia. false: CPU al máximo.
 */
esp_err_t drv_power_set_low_power(bool enable);

#endif /* DRV_POWER_H */
