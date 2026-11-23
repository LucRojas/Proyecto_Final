/**
 * @file sensor_filter.c
 * @brief Filtros de acondicionamiento de señal: media recortada y EMA.
 */

#include "sensor_filter.h"

float sensor_filter_trimmed_mean(float *samples, size_t n, size_t trim)
{
    for (size_t i = 1; i < n; i++) {
        float key = samples[i];
        size_t j = i;
        while (j > 0 && samples[j - 1] > key) {
            samples[j] = samples[j - 1];
            j--;
        }
        samples[j] = key;
    }

    float acum = 0.0f;
    for (size_t i = trim; i < n - trim; i++) {
        acum += samples[i];
    }
    return acum / (float)(n - 2 * trim);
}

float sensor_filter_ema_update(sensor_filter_ema_t *f, float x)
{
    if (!f->init) {
        f->y = x;
        f->init = true;
    } else {
        f->y += f->alpha * (x - f->y);
    }
    return f->y;
}

void sensor_filter_ema_reset(sensor_filter_ema_t *f)
{
    f->init = false;
}
