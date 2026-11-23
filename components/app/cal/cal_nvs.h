/**
 * @file cal_nvs.h
 * @brief Registros de calibración en NVS (namespace "sensor_cal").
 *
 * Cada sensor tiene un blob con las constantes que se usan para medir y las mediciones de las
 * que salieron. Lo usan sensor_cal y task_alim.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef CAL_NVS_H
#define CAL_NVS_H

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

typedef struct {
    const char *clave;
    void *reg; /* copia en RAM, la que se usa para medir */
    size_t tam;
    bool calibrado; /* false: valores de fábrica */
    void (*valores_fabrica)(void *reg);
    bool (*valido)(const void *reg); /* mismos límites que al calibrar */
} cal_nvs_registro_t;

/**
 * @brief Sin clave, con otro tamaño o fuera de los límites, deja los valores de fábrica.
 */
void cal_nvs_cargar(cal_nvs_registro_t *regs, size_t n);

/**
 * @brief Aplica el registro nuevo solo si se pudo guardar.
 */
esp_err_t cal_nvs_guardar(cal_nvs_registro_t *r, const void *nuevo);

/**
 * @brief Vuelve a los valores de fábrica y borra la clave.
 */
esp_err_t cal_nvs_borrar(cal_nvs_registro_t *r);

#endif /* CAL_NVS_H */
