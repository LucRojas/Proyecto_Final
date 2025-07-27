/**
 * @file display.h
 * 
 * @brief Módulo para la configuración y manejo de pantallas OLED.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#ifndef DISPLAY_H
#define DISPLAY_H

/*******************************************
 *      INCLUDES
 ******************************************/
#include "u8g2.h"
#include "u8g2_esp32_hal.h"
 #include "freertos/queue.h"
#include <stdio.h>
#include <math.h>

/*******************************************
 *      DEFINES / TYPES
 ******************************************/

// Estructura para parámetros de sincronización
typedef struct {
    SemaphoreHandle_t display_mutex;
} display_parameters_t;

/*******************************************
 *      VARIABLES
 ******************************************/

extern u8g2_t u8g2;
extern display_parameters_t display_params;

/*******************************************
 *      FUNCIONES
 ******************************************/
void display_init(void);
void task_display_init(void* pvParameters);
void task_display_print(void* pvParameters);

#endif // DISPLAY_H