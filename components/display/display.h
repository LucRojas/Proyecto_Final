/************************************************************************************************
 * @file display.h
 * @brief Módulo para la configuración y manejo de pantallas oled.
 *
 * Este archivo contiene las declaraciones de funciones, estructuras, constantes y variables
 * relacionadas con la configuración y manejo de pantallas OLED en un microcontrolador ESP32.
 * Incluye la inicialización del display, la selección de vistas (temperatura, luz, etc.) y
 * la actualización de la pantalla.
 *
 * @author Luciano Rojas
 * @date 19/02/2025
 * @version V1.00
 ************************************************************************************************/
#ifndef DISPLAY_H
#define DISPLAY_H
//------------------------------------------ INCLUDES ------------------------------------------//
#include "u8g2.h"
#include "u8g2_esp32_hal.h"
#include "freertos/queue.h"
#include "parametros.h"
#include <stdio.h>
#include <math.h>

//------------------------------------------ VARIABLES -----------------------------------------//
/**
 * @brief Enumeración para las vistas del display.
 *
 * Define los diferentes modos de visualización en la pantalla OLED.
 */
typedef enum {
    DISPLAY_VIEW,  
} display_view_t;

/**
 * @brief Estructura para los parámetros del display.
 *
 * Contiene el estado actual de la vista y un mutex para el acceso seguro al display.
 */
typedef struct {
    display_view_t current_view;
    SemaphoreHandle_t display_mutex; 
} display_parameters_t;

//----------------------------------------- FUNCIONES -----------------------------------------//
/**
 * @brief Inicializa el display OLED.
 *
 * Configura el hardware y la biblioteca U8g2 para el manejo del display.
 *
 * @return void
 */
void display_init(void);

/**
 * @brief Tarea de inicialización del display.
 *
 * Esta tarea inicializa el display y luego se elimina a sí misma.
 *
 * @param pvParameters Parámetros de la tarea (no utilizados en este caso).
 * @return void
 */
void task_display_init(void* pvParameters);

/**
 * @brief Tarea para actualizar y mostrar información en el display.
 *
 * Esta tarea se encarga de actualizar la pantalla OLED con la información correspondiente
 * a la vista actual (temperatura, luz, etc.).
 *
 * @param pvParameters Parámetros de la tarea (puntero a la estructura display_parameters_t).
 * @return void
 */
void task_display_print(void* pvParameters);

// Declaración del objeto U8g2 para el display
extern u8g2_t u8g2;

#endif // DISPLAY_H