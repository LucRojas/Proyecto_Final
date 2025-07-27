/**
 * @file i2c.h
 * 
 * @brief Definiciones para la configuración y manejo de la comunicación I2C.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#ifndef DRV_I2C_H
#define DRV_I2C_H

/*******************************************
 *      INCLUDES
 ******************************************/
 
#include "driver/i2c.h"
#include "esp_err.h"

/*******************************************
 *      DEFINES
 ******************************************/

#define I2C_MASTER_PORT I2C_NUM_0
#define I2C_MASTER_SCL  GPIO_NUM_22
#define I2C_MASTER_SDA  GPIO_NUM_21
#define I2C_MASTER_FREQ 100000  // 100kHz

/*******************************************
 *      FUNCIONES
 ******************************************/
esp_err_t drv_i2c_init(void);
void task_drv_i2c_init(void* pvParameters);

#endif