/**
 * @file sensor_filter.h
 * @brief Filtros de acondicionamiento de señal: media recortada y EMA.
 */

#ifndef SENSOR_FILTER_H
#define SENSOR_FILTER_H

#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estado de un filtro exponencial (EMA): y += alpha * (x - y).
 */
typedef struct {
    float alpha;
    float y;
    bool init;
} sensor_filter_ema_t;

/**
 * @brief Media recortada: ordena las muestras, descarta `trim` en cada extremo y promedia el resto.
 * @note Ordena el arreglo in-place. Requiere n > 2 * trim.
 */
float sensor_filter_trimmed_mean(float *samples, size_t n, size_t trim);

/**
 * @brief Aplica una muestra al EMA. La primera muestra inicializa la salida.
 */
float sensor_filter_ema_update(sensor_filter_ema_t *f, float x);

/**
 * @brief Reinicia el EMA: la próxima muestra vuelve a inicializar la salida.
 */
void sensor_filter_ema_reset(sensor_filter_ema_t *f);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_FILTER_H */
