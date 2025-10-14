/**
 * @file sens_TDS.h
 * @brief Módulo para leer el sensor de TDS usando el ADC externo.
 */

#ifndef SENS_TDS_H_
#define SENS_TDS_H_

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
 * @brief Lee el sensor de TDS.
 */
void task_sens_TDS_read(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* SENS_TDS_H_ */
