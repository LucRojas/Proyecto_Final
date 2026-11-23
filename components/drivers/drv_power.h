/**
 * @file drv_power.h
 * @brief Driver de alimentación: detección de fuente externa, control del cargador
 *        y modo de bajo consumo del ESP32.
 *
 * VCC_DET: VBUS/2 (divisor R19/R20 de la placa del cargador), alto con fuente externa.
 * CHRG_EN: pin CE del TP4056 (activo alto, pull-up R16 a VD_IN). Sin fuente externa
 * debe quedar en bajo: en alto inyecta corriente en VD_IN y levanta el gate del
 * MOSFET del power-path (Q2).
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef DRV_POWER_H
#define DRV_POWER_H

#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DRV_POWER_GPIO_VCC_DET  GPIO_NUM_27
#define DRV_POWER_GPIO_CHRG_EN  GPIO_NUM_23

/**
 * @brief Callback de cambio de VCC_DET. Se ejecuta en contexto de interrupción.
 */
typedef void (*drv_power_vcc_cb_t)(void);

/**
 * @brief Configura VCC_DET (entrada) y CHRG_EN (salida, inicializada según VCC_DET).
 *        No habilita el bajo consumo ni la interrupción.
 */
esp_err_t drv_power_init(void);

/**
 * @brief Nivel actual de VCC_DET.
 * @return true si hay alimentación externa.
 */
bool drv_power_vcc_present(void);

/**
 * @brief Habilita o deshabilita el cargador (CHRG_EN).
 */
void drv_power_charger_enable(bool enable);

/**
 * @brief Instala la interrupción de VCC_DET y la habilita como fuente de despertar
 *        del light-sleep. La interrupción es por nivel y se dispara una sola vez:
 *        luego de atenderla se debe llamar a drv_power_vcc_irq_arm(). La ISR deja
 *        CHRG_EN en bajo antes de invocar el callback.
 */
esp_err_t drv_power_vcc_irq_start(drv_power_vcc_cb_t cb);

/**
 * @brief Arma la interrupción de VCC_DET para el nivel opuesto al indicado.
 * @param present Estado actual de la alimentación externa.
 */
void drv_power_vcc_irq_arm(bool present);

/**
 * @brief Deshabilita la interrupción y el despertar por VCC_DET (llamar desde la tarea
 *        luego del callback, antes de esperar el antirrebote).
 */
void drv_power_vcc_irq_disarm(void);

/**
 * @brief Configura la gestión de energía del ESP32.
 * @param enable true: light-sleep automático y escalado de frecuencia;
 *               false: CPU a frecuencia máxima sin light-sleep.
 */
esp_err_t drv_power_set_low_power(bool enable);

#ifdef __cplusplus
}
#endif

#endif /* DRV_POWER_H */
