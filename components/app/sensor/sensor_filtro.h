/**
 * @file sensor_filtro.h
 * @brief Filtros de acondicionamiento de señal: media recortada y EMA.
 */

#ifndef SENSOR_FILTRO_H
#define SENSOR_FILTRO_H

#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Estado de un filtro exponencial (EMA): y += alpha * (x - y).
 */
typedef struct {
    float alfa;
    float y;
    bool iniciado;
} sensor_filtro_pasabajos_t;

/**
 * @brief Media recortada: ordena las muestras, descarta `trim` en cada extremo y promedia el resto.
 * @note Ordena el arreglo in-place. Requiere n > 2 * trim.
 */
float sensor_filtro_media_recortada(float *muestras, size_t n, size_t recorte);

/**
 * @brief Aplica una muestra al EMA. La primera muestra inicializa la salida.
 */
float sensor_filtro_pasabajos_actualizar(sensor_filtro_pasabajos_t *f, float x);

/**
 * @brief Reinicia el EMA: la próxima muestra vuelve a inicializar la salida.
 */
void sensor_filtro_pasabajos_reiniciar(sensor_filtro_pasabajos_t *f);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_FILTRO_H */
