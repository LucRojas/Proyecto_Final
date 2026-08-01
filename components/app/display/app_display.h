/**
 * @file app_display.h
 * @brief Capa de aplicación para manejo de la información en el display.
 *
 * Este módulo encapsula las funciones de alto nivel para mostrar
 * información específica del proyecto en el OLED SSD1306.
 * Utiliza el driver de bajo nivel drv_ssd1306.
 *
 * @author Luciano Rojas
 * @date 2025-09
 */

#pragma once

#ifndef APP_DISPLAY_H
#define APP_DISPLAY_H

// --------------------------------------------------------------------------
// Includes
// --------------------------------------------------------------------------
#include <stdint.h>
#include "app_shared.h"

// --------------------------------------------------------------------------
// Funciones
// --------------------------------------------------------------------------
/**
 * @brief Inicializa la aplicación de display.
 */
void app_display_init(void);

/**
 * @brief Muestra un mensaje de bienvenida en pantalla.
 */
void app_display_welcome(void);

/**
 * @brief Muestra un valor numérico acompañado de un texto descriptivo.
 *
 * @param label Etiqueta o descripción.
 * @param value Valor entero a mostrar.
 */
void app_display_show_value(const char *label, int value);

/**
 * @brief Muestra las cuatro magnitudes medidas por task_sensor.
 *
 * @param data Datos de sensores a mostrar.
 */
void app_display_show_sensors(const sensor_data_t *data);

/**
 * @brief Task de inicialización de display.
 * 
 * @param pvParameters Parámetros de la tarea.
 */
void task_app_display_init(void* pvParameters);

#endif /* APP_DISPLAY_H */
