/**
 * @file drv_ads1115.h
 * @brief ADC ADS1115 (16 bits, 4 canales) en modo single-shot.
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#ifndef DRV_ADS1115_H
#define DRV_ADS1115_H

#include <stdint.h>
#include "esp_err.h"

#define ADS1115_REG_CONVERSION 0x00
#define ADS1115_REG_CONFIG     0x01
#define ADS1115_REG_LO_THRESH  0x02
#define ADS1115_REG_HI_THRESH  0x03

/* Registro de configuración (hoja de datos, tabla 8) */
#define ADS1115_OS_SINGLE (1 << 15) /* escritura: inicia conversión; lectura: 1 = terminada */

#define ADS1115_MUX_AIN0_GND (0x4000)
#define ADS1115_MUX_AIN1_GND (0x5000)
#define ADS1115_MUX_AIN2_GND (0x6000)
#define ADS1115_MUX_AIN3_GND (0x7000)

#define ADS1115_PGA_6_144V (0b000 << 9)
#define ADS1115_PGA_4_096V (0b001 << 9)
#define ADS1115_PGA_2_048V (0b010 << 9)
#define ADS1115_PGA_1_024V (0b011 << 9)
#define ADS1115_PGA_0_512V (0b100 << 9)
#define ADS1115_PGA_0_256V (0b101 << 9)

#define ADS1115_MODE_CONTINUOUS (0 << 8)
#define ADS1115_MODE_SINGLESHOT (1 << 8)

#define ADS1115_DR_8SPS   (0b000 << 5)
#define ADS1115_DR_16SPS  (0b001 << 5)
#define ADS1115_DR_32SPS  (0b010 << 5)
#define ADS1115_DR_64SPS  (0b011 << 5)
#define ADS1115_DR_128SPS (0b100 << 5)
#define ADS1115_DR_250SPS (0b101 << 5)
#define ADS1115_DR_475SPS (0b110 << 5)
#define ADS1115_DR_860SPS (0b111 << 5)

#define ADS1115_COMP_DISABLE 0x0003

esp_err_t drv_ads1115_init(void);

/**
 * @brief Configura el canal, espera la conversión y lee, sin que otra tarea pueda cambiar
 *        el MUX en el medio.
 * @param vref Fondo de escala del PGA elegido (por ejemplo 4.096 con ADS1115_PGA_4_096V).
 */
esp_err_t drv_ads1115_read_channel(uint8_t channel, uint16_t pga, float vref, int16_t *raw, float *voltage);

/**
 * @brief Lecturas fallidas seguidas, de cualquier tarea. Vuelve a 0 con la primera exitosa.
 */
uint32_t drv_ads1115_consecutive_failures(void);

#endif /* DRV_ADS1115_H */
