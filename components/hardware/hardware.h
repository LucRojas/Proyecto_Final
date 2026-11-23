/**
 * @file hardware.h
 * @brief Conexionado de la placa: GPIO, direcciones I2C, canales del ADC y divisores resistivos.
 *
 * Única referencia del hardware para el firmware; cada valor se corresponde con el esquemático.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef HARDWARE_H
#define HARDWARE_H

/* =========================
 *        BUS I2C
 * ========================= */

#define HW_I2C_PUERTO      0
#define HW_GPIO_I2C_SDA    21
#define HW_GPIO_I2C_SCL    22
#define HW_I2C_FREC_HZ     400000 /* Fast Mode: lo admiten el ADS1115 y el SH1106 */

#define HW_I2C_DIR_ADS1115 0x48   /* ADDR a GND (VDD: 0x49, SDA: 0x4A, SCL: 0x4B) */
#define HW_I2C_DIR_OLED    0x3C   /* 7 bits (0x78 en la notación de 8 bits de u8g2) */

/* =========================
 *     ADC ADS1115 (VDD = 3,3 V)
 * ========================= */

#define HW_ADC_CANAL_TDS       0  /* AIN0: SEN0244 */
#define HW_ADC_CANAL_PH        1  /* AIN1: PH-4502C, sin divisor */
#define HW_ADC_CANAL_TURBIDEZ  2  /* AIN2: SEN0189 a 5 V, detrás del divisor 1/2 */
#define HW_ADC_CANAL_BATERIA   3  /* AIN3: BAT+, detrás del divisor R12-R13 */

#define HW_DIVISOR_TURBIDEZ    2.0f /* V_sensor / V_AIN2 */
#define HW_DIVISOR_BATERIA     2.0f /* V_BAT / V_AIN3 */

/* =========================
 *       OTROS GPIO
 * ========================= */

#define HW_GPIO_DS18B20  4   /* bus OneWire */

/* VCC_DET: VBUS/2 (divisor R19/R20 de la placa del cargador), alto con fuente externa.
 * Se evitan GPIO36/39: falsas interrupciones con el WiFi en modem-sleep. */
#define HW_GPIO_VCC_DET  27

/* CHRG_EN: pin CE del TP4056 (activo alto, pull-up R16 a VD_IN). Sin fuente externa debe
 * quedar en bajo: en alto inyecta corriente en VD_IN y levanta el gate del MOSFET Q2. */
#define HW_GPIO_CHRG_EN  23

#endif /* HARDWARE_H */
