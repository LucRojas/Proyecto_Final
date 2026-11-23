/**
 * @file srv_hora.c
 * @brief Implementación de la hora del sistema por SNTP.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "srv_hora.h"

#include <sys/time.h>

#include "esp_netif_sntp.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "SRV_HORA";

#define HORA_SERVIDOR_SNTP   "pool.ntp.org"
#define HORA_EPOCH_MINIMA_S  1700000000 /* anterior a nov-2023: el RTC no está sincronizado */

static bool s_iniciado;

void srv_hora_iniciar(void)
{
    if (s_iniciado) {
        return;
    }
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(HORA_SERVIDOR_SNTP);
    esp_err_t err = esp_netif_sntp_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "No se pudo iniciar SNTP: %s", esp_err_to_name(err));
        return;
    }
    s_iniciado = true;
    ESP_LOGI(TAG, "SNTP iniciado (%s)", HORA_SERVIDOR_SNTP);
}

bool srv_hora_unix_ms(int64_t t_us, int64_t *unix_ms)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    if (tv.tv_sec < HORA_EPOCH_MINIMA_S) {
        return false;
    }
    int64_t ahora_ms = (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
    int64_t antiguedad_ms = (esp_timer_get_time() - t_us) / 1000;
    *unix_ms = ahora_ms - antiguedad_ms;
    return true;
}
