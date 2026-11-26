/**
 * @file sensor_filtro.c
 * @brief Media recortada y filtro pasabajos de primer orden.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "sensor_filtro.h"

float sensor_filtro_media_recortada(float *muestras, size_t n, size_t recorte)
{
    for (size_t i = 1; i < n; i++) {
        float clave = muestras[i];
        size_t j = i;
        while (j > 0 && muestras[j - 1] > clave) {
            muestras[j] = muestras[j - 1];
            j--;
        }
        muestras[j] = clave;
    }

    float acum = 0.0f;
    for (size_t i = recorte; i < n - recorte; i++) {
        acum += muestras[i];
    }
    return acum / (float)(n - 2 * recorte);
}

float sensor_filtro_pasabajos_actualizar(sensor_filtro_pasabajos_t *f, float x)
{
    if (!f->iniciado) {
        f->y = x;
        f->iniciado = true;
    } else {
        f->y += f->alfa * (x - f->y);
    }
    return f->y;
}

void sensor_filtro_pasabajos_reiniciar(sensor_filtro_pasabajos_t *f)
{
    f->iniciado = false;
}
