/**
 * @file sens_pH4502.h
 * @brief Declaraciones del sensor de pH PH-4502C
 */

#ifndef SENS_PH4502_H_
#define SENS_PH4502_H_

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "drv_ads1115.h"

/**
 * @brief Tarea periódica de lectura del sensor de pH
 */
void task_sens_pH4502_read(void *pvParameters);

/**
 * @brief Convierte el voltaje leído a valor de pH aproximado
 * 
 * @param voltaje Voltaje en V leído desde el sensor
 * @return float Valor de pH calculado
 */
float sens_pH4502_voltaje_to_pH(float voltaje);

#endif /* SENS_PH4502_H_ */
