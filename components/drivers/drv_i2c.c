/**
 * @file i2c.c
 * 
 * @brief Módulo para la configuración y manejo de la comunicación I2C.
 * 
 * @author Luciano Rojas
 * @date 2025-07
 */

#include "drv_i2c.h"
#include "esp_log.h"

/**
 * @brief Inicializa el bus I2C en modo maestro.
 * 
 * @return esp_err_t ESP_OK si se inicializó correctamente, o un código de error.
 */
esp_err_t drv_i2c_init(void) {
    
    esp_err_t err;

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA,
        .scl_io_num = I2C_MASTER_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ,
    };

    err = i2c_param_config(I2C_MASTER_PORT, &conf);
    if(err != ESP_OK)   {return err;}
    err = i2c_driver_install(I2C_MASTER_PORT, I2C_MODE_MASTER, 0, 0, 0);
    if(err != ESP_OK)   {return err;}

    return ESP_OK;
}

/**
 * @brief Task i2c.
 * 
 * @param pvParameters Parámetros de la tarea.
 */
void task_drv_i2c_init(void* pvParameters){
    drv_i2c_init();
    vTaskDelete(NULL);
}
