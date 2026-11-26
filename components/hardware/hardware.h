/**
 * @file hardware.h
 * @brief Conexionado de la placa: GPIO, direcciones I2C, canales del ADC y divisores.
 *
 * Cada valor corresponde al esquemático.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef HARDWARE_H
#define HARDWARE_H

/* --- Bus I2C --- */

#define HW_I2C_PORT     0
#define HW_GPIO_I2C_SDA 21
#define HW_GPIO_I2C_SCL 22
#define HW_I2C_FREQ_HZ  400000 /* Fast Mode: lo admiten el ADS1115 y el SH1106 */

#define HW_I2C_ADDR_ADS1115 0x48 /* ADDR a GND (VDD: 0x49, SDA: 0x4A, SCL: 0x4B) */
#define HW_I2C_ADDR_OLED    0x3C

/* --- ADS1115 (VDD = 3,3 V, entrada máxima 3,6 V) --- */

#define HW_ADC_CH_TDS       0 /* AIN0: SEN0244 */
#define HW_ADC_CH_PH        1 /* AIN1: PH-4502C a 5 V, detrás del divisor 10k/22k */
#define HW_ADC_CH_TURBIDITY 2 /* AIN2: SEN0189 a 5 V, detrás del divisor 1/2 */
#define HW_ADC_CH_BATTERY   3 /* AIN3: BAT+, detrás del divisor R12-R13 */

#define HW_DIVIDER_TURBIDITY 2.0f /* V_sensor / V_AIN2 */
#define HW_DIVIDER_BATTERY   2.0f /* V_BAT / V_AIN3 */

/* --- Otros GPIO --- */

#define HW_GPIO_DS18B20 4

/* VCC_DET = VBUS/2 (R19/R20 de la placa del cargador): alto con fuente externa.
 * No se usan GPIO36/39: dan falsas interrupciones con el WiFi en modem-sleep. */
#define HW_GPIO_VCC_DET 27

/* CHRG_EN: pin CE del TP4056 (activo alto, pull-up R16 a VD_IN). A batería tiene que quedar
 * en bajo: en alto inyecta corriente en VD_IN y levanta el gate de Q2. */
#define HW_GPIO_CHRG_EN 23

#endif /* HARDWARE_H */
