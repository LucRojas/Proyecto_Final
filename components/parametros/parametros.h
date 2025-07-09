/************************************************************************************************
 * @file parametros.h
 * @brief Definición de parámetros y constantes del sistema.
 *
 * Este archivo contiene las definiciones de constantes, pines GPIO, configuraciones de UART,
 * parámetros de ADC, calibración y otros valores utilizados en el sistema.
 *
 * @author Luciano Rojas
 * @date 19/02/2025
 * @version V1.00
 ************************************************************************************************/

 #ifndef PARAMETROS_H
 #define PARAMETROS_H
 
 //------------------------------------------ INCLUDES ------------------------------------------//
 #include "freertos/FreeRTOS.h"
 #include "freertos/queue.h"
 
 //------------------------------------------ CONSTANTES ----------------------------------------//
 
 /************************GPIO************************/ 
 /**
  * @brief Pin GPIO para la funcionalidad DISPLAY.
  */
 #define DISPLAY_GPIO GPIO_NUM_19
 
 
 /************************I2C************************/ 
 /**
  * @brief Pin SDA para la comunicación I2C.
  */
 #define PIN_SDA 21
 
 /**
  * @brief Pin SCL para la comunicación I2C.
  */
 #define PIN_SCL 22
 

 //------------------------------------------ ESTRUCTURAS --------------------------------------//
 /**
  * @brief Estructura para el control de banderas.
  *
  * Contiene banderas para controlar el estado del sistema.
  */
 typedef struct {
     bool bit;
 } flagControl;
 
 //------------------------------------------ VARIABLES ----------------------------------------//
 /**
  * @brief Instancia global de la estructura de control de banderas.
  */
 extern flagControl flagCtrl;
 
 #endif // PARAMETROS_H