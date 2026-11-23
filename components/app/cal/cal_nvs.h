/**
 * @file cal_nvs.h
 * @brief Persistencia de los registros de calibración en NVS (namespace "sensor_cal").
 *
 * Cada sensor tiene un registro (blob) con las constantes que se usan para medir y las
 * mediciones de las que salieron. Lo usan sensor_cal (temperatura, pH, TDS, turbidez) y
 * task_power (batería).
 */

#ifndef CAL_NVS_H
#define CAL_NVS_H

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Registro de calibración de un sensor: copia en RAM, clave NVS y sus reglas.
 */
typedef struct {
    const char *clave;
    void *reg;                             /* registro en RAM (el que se usa para medir) */
    size_t tam;
    bool calibrado;                        /* false: valores de fábrica */
    void (*valores_fabrica)(void *reg);
    bool (*valido)(const void *reg);       /* mismos límites que la calibración */
} cal_nvs_registro_t;

/**
 * @brief Carga los registros. Sin clave, con tamaño distinto o fuera de los límites:
 *        valores de fábrica.
 */
void cal_nvs_cargar(cal_nvs_registro_t *regs, size_t n);

/**
 * @brief Guarda un registro nuevo y, solo si se pudo persistir, lo aplica.
 */
esp_err_t cal_nvs_guardar(cal_nvs_registro_t *r, const void *nuevo);

/**
 * @brief Restaurar fábrica: aplica los valores por defecto y borra la clave.
 */
esp_err_t cal_nvs_borrar(cal_nvs_registro_t *r);

#ifdef __cplusplus
}
#endif

#endif /* CAL_NVS_H */
