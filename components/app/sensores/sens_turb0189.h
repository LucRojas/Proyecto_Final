/**
 * @file sens_turb0189.h
 * @brief Módulo para leer el sensor de turbidez DFRobot SEN0189 usando el ADC externo.
 */

#ifndef SENS_TURB0189_H_
#define SENS_TURB0189_H_

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "drv_ads1115.h"   
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Lee el sensor de turbidez.
 */
void task_sens_turb0189_read(void *pvParameters);

/**
 * @brief Realiza una única lectura de voltaje del sensor de turbidez.
 *
 * @param voltage Puntero donde se almacenará el voltaje leído
 * @return esp_err_t ESP_OK si la lectura fue correcta
 */
esp_err_t sens_turb0189_read_voltage(float *voltage);

#ifdef __cplusplus
}
#endif

#endif /* SENS_TURB0189_H_ */
