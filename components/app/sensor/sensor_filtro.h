/**
 * @file sensor_filtro.h
 * @brief Media recortada y filtro pasabajos IIR de primer orden.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef SENSOR_FILTRO_H
#define SENSOR_FILTRO_H

#include <stdbool.h>
#include <stddef.h>

/* y[n] = y[n-1] + alfa * (x[n] - y[n-1]), con alfa = 1 - exp(-T / tau). */
typedef struct {
    float alfa;
    float y;
    bool iniciado;
} sensor_filtro_pasabajos_t;

/**
 * @brief Descarta recorte muestras en cada extremo y promedia el resto.
 * @note Ordena el arreglo. Requiere n > 2 * recorte.
 */
float sensor_filtro_media_recortada(float *muestras, size_t n, size_t recorte);

/**
 * @brief La primera muestra después de iniciar o reiniciar se toma como salida.
 */
float sensor_filtro_pasabajos_actualizar(sensor_filtro_pasabajos_t *f, float x);

void sensor_filtro_pasabajos_reiniciar(sensor_filtro_pasabajos_t *f);

#endif /* SENSOR_FILTRO_H */
