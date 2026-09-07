/**
 * @file drv_ads1115.h
 * @brief Definiciones y funciones básicas para el ADC ADS1115.
 *
 * @author Luciano Rojas
 * @date 2025-10
 */

#ifndef DRV_ADS1115_H
#define DRV_ADS1115_H

/*******************************************
 *      INCLUDES
 ******************************************/
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdint.h>

/*******************************************
 *      DEFINICIONES DE REGISTROS
 ******************************************/
#define ADS1115_REG_CONVERSION   0x00
#define ADS1115_REG_CONFIG       0x01
#define ADS1115_REG_LO_THRESH    0x02
#define ADS1115_REG_HI_THRESH    0x03

/*******************************************
 *      DIRECCIONES I2C
 ******************************************/
#define ADS1115_I2C_ADDRESS   0x48  // Dirección por defecto (ADDR = GND)
                                    // Si ADDR = GND → 0x48
                                    // Si ADDR = VDD → 0x49
                                    // Si ADDR = SDA → 0x4A
                                    // Si ADDR = SCL → 0x4B

/*******************************************
 *      CONFIGURACIÓN DE BITS
 ******************************************/
// OS: Operational status / start conversion (bit 15)
#define ADS1115_OS_SINGLE        (1 << 15)

// MUX: Multiplexor de entrada (bits 14–12)
#define ADS1115_MUX_AIN0_GND     (0x4000)
#define ADS1115_MUX_AIN1_GND     (0x5000)
#define ADS1115_MUX_AIN2_GND     (0x6000)
#define ADS1115_MUX_AIN3_GND     (0x7000)

// PGA: Ganancia programable (bits 11–9)
#define ADS1115_PGA_6_144V       (0b000 << 9)
#define ADS1115_PGA_4_096V       (0b001 << 9)
#define ADS1115_PGA_2_048V       (0b010 << 9) // default
#define ADS1115_PGA_1_024V       (0b011 << 9)
#define ADS1115_PGA_0_512V       (0b100 << 9)
#define ADS1115_PGA_0_256V       (0b101 << 9)

// MODE: Modo de conversión (bit 8)
#define ADS1115_MODE_CONTINUOUS  (0 << 8)
#define ADS1115_MODE_SINGLESHOT  (1 << 8)

// DR: Frecuencia de muestreo (bits 7–5)
#define ADS1115_DR_8SPS          (0b000 << 5)
#define ADS1115_DR_16SPS         (0b001 << 5)
#define ADS1115_DR_32SPS         (0b010 << 5)
#define ADS1115_DR_64SPS         (0b011 << 5)
#define ADS1115_DR_128SPS        (0b100 << 5) // default
#define ADS1115_DR_250SPS        (0b101 << 5)
#define ADS1115_DR_475SPS        (0b110 << 5)
#define ADS1115_DR_860SPS        (0b111 << 5)

// Comparator (bits 4–0)
#define ADS1115_COMP_DISABLE     0x0003

extern SemaphoreHandle_t xSemaphoreADS1115;

/*******************************************
 *      FUNCIONES
 ******************************************/
esp_err_t drv_ads1115_init(void);
esp_err_t drv_ads1115_write_register(uint8_t reg, uint16_t value);
esp_err_t drv_ads1115_read_register(uint8_t reg, uint16_t *value);
esp_err_t drv_ads1115_start_single(uint8_t channel, uint16_t pga);
esp_err_t drv_ads1115_read_single(int16_t *raw, float *voltage, float vref);

/**
 * @brief Lee un canal completo (configura, espera conversión y lee) de forma atómica.
 * @param channel Canal de entrada (0–3)
 * @param pga Configuración de ganancia (ADS1115_PGA_x)
 * @param vref Rango de referencia acorde al PGA (por ejemplo, 4.096)
 * @param raw Valor crudo (ADC)
 * @param voltage Valor convertido en voltaje
 * @return ESP_OK si la lectura fue exitosa.
 */
esp_err_t drv_ads1115_read_channel(uint8_t channel, uint16_t pga, float vref,
                                   int16_t *raw, float *voltage);

void task_drv_ads1115_init(void *pvParameters);

#endif /* DRV_ADS1115_H */
