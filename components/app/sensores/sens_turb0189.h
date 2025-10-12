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

#ifdef __cplusplus
}
#endif

#endif /* SENS_TURB0189_H_ */
