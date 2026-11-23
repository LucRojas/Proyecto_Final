/**
 * @file srv_wifi.c
 * @brief Implementación de la conectividad WiFi: selección de red, reconexión y paso a AP.
 *
 * Todo transcurre en el handler de eventos de WiFi/IP (event loop por defecto):
 *   STA_START -> escaneo -> candidatas (guardadas visibles por RSSI, luego el resto)
 *   STA_DISCONNECTED -> reintentos por red -> siguiente candidata -> AP
 *   GOT_IP -> la red pasa a ser la primera de la lista
 * Desde el AP, un timer de 60 s escanea (sin clientes conectados) y vuelve a STA si ve
 * una red guardada.
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#include "srv_wifi.h"
#include "srv_portal.h"
#include "srv_dns.h"

#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "SRV_WIFI";

#define WIFI_REINTENTOS_POR_RED      3
#define WIFI_AP_RETORNO_PERIODO_US   (60LL * 1000 * 1000)
#define WIFI_AP_MAX_CLIENTES         4
#define WIFI_ESCANEO_MAX_REGISTROS   32
#define WIFI_ESCANEO_CANAL_MAX_MS    80   /* permanencia por canal (escaneo activo) */
#define WIFI_ESCANEO_CANAL_PROPIO_MS 100  /* vuelta al canal propio entre canales (AP activo) */
#define WIFI_INTERVALO_ESCUCHA       3    /* beacons entre escuchas en modem-sleep máximo */

static volatile srv_wifi_estado_t s_estado = SRV_WIFI_DESCONECTADO;
static srv_wifi_cb_t s_al_cambiar = NULL;
static int s_reintentos = 0;
static volatile bool s_seleccion_pendiente = false;
static volatile bool s_verificar_retorno = false;
static esp_timer_handle_t s_timer_retorno = NULL;
static bool s_conectado_alguna_vez = false;
static volatile bool s_iniciado = false;
static volatile bool s_bajo_consumo = false;
static esp_netif_t *s_ap_netif = NULL;

static srv_wifi_ap_t s_escaneo[SRV_WIFI_ESCANEO_MAX];
static uint8_t s_escaneo_n = 0;
static volatile bool s_escaneando = false;
static SemaphoreHandle_t s_escaneo_mutex = NULL;

/* Candidatas de la selección en curso: índices de la lista de redes guardadas. */
static uint8_t s_cand[SRV_WIFI_REDES_MAX];
static uint8_t s_cand_n = 0;
static uint8_t s_cand_idx = 0;
static uint8_t s_cand_visibles = 0; /* las primeras s_cand_visibles aparecieron en el escaneo */

static void wifi_iniciar_ap(void);
static void wifi_iniciar_sta(void);

/**
 * @brief Único punto de escritura del estado: avisa al suscriptor si cambió.
 */
static void wifi_cambiar_estado(srv_wifi_estado_t nuevo)
{
    if (nuevo == s_estado) {
        return;
    }
    s_estado = nuevo;
    if (s_al_cambiar != NULL) {
        s_al_cambiar(nuevo);
    }
}

static bool wifi_escaneo_iniciar(void)
{
    if (s_escaneando) {
        return true;
    }

    wifi_scan_config_t cfg = {
        .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active.max = WIFI_ESCANEO_CANAL_MAX_MS,
        .home_chan_dwell_time = WIFI_ESCANEO_CANAL_PROPIO_MS,
    };
    esp_err_t err = esp_wifi_scan_start(&cfg, false);
    if (err == ESP_OK) {
        s_escaneando = true;
        return true;
    }
    ESP_LOGW(TAG, "No se pudo iniciar el escaneo: %s", esp_err_to_name(err));
    return false;
}

static int wifi_cmp_rssi(const void *a, const void *b)
{
    return ((const wifi_ap_record_t *)b)->rssi - ((const wifi_ap_record_t *)a)->rssi;
}

/**
 * @brief Guarda el resultado del escaneo: sin SSID ocultos ni repetidos, de mayor a menor RSSI.
 */
static void wifi_escaneo_fin(void)
{
    uint16_t n = WIFI_ESCANEO_MAX_REGISTROS;
    wifi_ap_record_t *registros = calloc(n, sizeof(wifi_ap_record_t));
    if (registros == NULL) {
        esp_wifi_clear_ap_list();
        s_escaneando = false;
        return;
    }
    if (esp_wifi_scan_get_ap_records(&n, registros) != ESP_OK) {
        n = 0;
    }
    qsort(registros, n, sizeof(wifi_ap_record_t), wifi_cmp_rssi);

    xSemaphoreTake(s_escaneo_mutex, portMAX_DELAY);
    s_escaneo_n = 0;
    for (uint16_t i = 0; i < n && s_escaneo_n < SRV_WIFI_ESCANEO_MAX; i++) {
        const char *ssid = (const char *)registros[i].ssid;
        if (ssid[0] == '\0') {
            continue;
        }
        bool repetida = false;
        for (uint8_t j = 0; j < s_escaneo_n && !repetida; j++) {
            repetida = strcmp(s_escaneo[j].ssid, ssid) == 0;
        }
        if (repetida) {
            continue;
        }
        srv_wifi_ap_t *ap = &s_escaneo[s_escaneo_n++];
        strlcpy(ap->ssid, ssid, sizeof(ap->ssid));
        ap->rssi = registros[i].rssi;
        ap->segura = registros[i].authmode != WIFI_AUTH_OPEN;
    }
    xSemaphoreGive(s_escaneo_mutex);

    free(registros);
    s_escaneando = false;
    ESP_LOGI(TAG, "Escaneo completo: %u redes", s_escaneo_n);
}

static void wifi_probar_candidata(void)
{
    char ssid[SRV_WIFI_SSID_MAX_LEN + 1];
    char clave[SRV_WIFI_CLAVE_MAX_LEN + 1];
    srv_wifi_redes_leer(s_cand[s_cand_idx], ssid, clave);

    /* ssid[32] y password[64] de ESP-IDF no reservan el terminador: un SSID de 32 caracteres
     * o una clave de 64 se copian completos (strlcpy los truncaría en un carácter). */
    wifi_config_t sta_config = { 0 };
    memcpy(sta_config.sta.ssid, ssid, strnlen(ssid, sizeof(sta_config.sta.ssid)));
    memcpy(sta_config.sta.password, clave, strnlen(clave, sizeof(sta_config.sta.password)));
    sta_config.sta.listen_interval = WIFI_INTERVALO_ESCUCHA;

    ESP_LOGI(TAG, "Intentando red guardada \"%s\" (%u/%u)", ssid, s_cand_idx + 1, s_cand_n);
    s_reintentos = 0;
    wifi_cambiar_estado(SRV_WIFI_CONECTANDO);
    esp_wifi_set_config(WIFI_IF_STA, &sta_config);
    esp_wifi_connect();
}

/**
 * @brief Arma la lista de candidatas (guardadas visibles por RSSI, luego el resto) y prueba la primera.
 */
static void wifi_seleccionar_y_conectar(void)
{
    s_seleccion_pendiente = false;
    s_cand_n = 0;
    s_cand_idx = 0;
    bool usada[SRV_WIFI_REDES_MAX] = { 0 };

    xSemaphoreTake(s_escaneo_mutex, portMAX_DELAY);
    for (uint8_t i = 0; i < s_escaneo_n; i++) {
        int idx = srv_wifi_redes_buscar(s_escaneo[i].ssid);
        if (idx >= 0 && !usada[idx]) {
            usada[idx] = true;
            s_cand[s_cand_n++] = idx;
        }
    }
    xSemaphoreGive(s_escaneo_mutex);
    s_cand_visibles = s_cand_n;

    uint8_t guardadas = srv_wifi_redes_cantidad();
    for (uint8_t i = 0; i < guardadas; i++) {
        if (!usada[i]) {
            s_cand[s_cand_n++] = i;
        }
    }

    if (s_cand_n == 0) {
        wifi_iniciar_ap();
        return;
    }
    wifi_probar_candidata();
}

static bool wifi_red_guardada_visible(void)
{
    bool visible = false;
    xSemaphoreTake(s_escaneo_mutex, portMAX_DELAY);
    for (uint8_t i = 0; i < s_escaneo_n && !visible; i++) {
        visible = srv_wifi_redes_buscar(s_escaneo[i].ssid) >= 0;
    }
    xSemaphoreGive(s_escaneo_mutex);
    return visible;
}

static void wifi_salir_ap(void)
{
    ESP_LOGI(TAG, "Red guardada disponible, saliendo de aprovisionamiento");
    esp_timer_stop(s_timer_retorno);
    srv_portal_detener();
    srv_dns_detener();

    wifi_cambiar_estado(SRV_WIFI_CONECTANDO);
    esp_wifi_stop();
    wifi_iniciar_sta();
}

static void wifi_timer_retorno_cb(void *arg)
{
    if (s_estado != SRV_WIFI_APROVISIONANDO || srv_wifi_redes_cantidad() == 0 || s_escaneando) {
        return;
    }
    wifi_sta_list_t clientes;
    if (esp_wifi_ap_get_sta_list(&clientes) == ESP_OK && clientes.num > 0) {
        return; /* no se interrumpe a quien está usando el portal */
    }
    s_verificar_retorno = true;
    if (!wifi_escaneo_iniciar()) {
        s_verificar_retorno = false;
    }
}

static void wifi_evento_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
        wifi_escaneo_fin();
        if (s_estado == SRV_WIFI_APROVISIONANDO) {
            if (s_verificar_retorno) {
                s_verificar_retorno = false;
                if (wifi_red_guardada_visible()) {
                    wifi_salir_ap();
                }
            }
        } else if (s_seleccion_pendiente) {
            wifi_seleccionar_y_conectar();
        }
        return;
    }
    if (s_estado == SRV_WIFI_APROVISIONANDO) {
        return;
    }

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        wifi_cambiar_estado(SRV_WIFI_CONECTANDO);
        s_seleccion_pendiente = true;
        if (!wifi_escaneo_iniciar()) {
            wifi_seleccionar_y_conectar();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_seleccion_pendiente) {
            return;
        }
        /* Una red que no apareció en el escaneo se prueba una sola vez. */
        int max_reintentos = (s_conectado_alguna_vez || s_cand_idx < s_cand_visibles) ? WIFI_REINTENTOS_POR_RED : 0;
        if (s_reintentos >= max_reintentos) {
            if (s_conectado_alguna_vez) {
                ESP_LOGW(TAG, "Se perdio la red, buscando redes guardadas");
                s_conectado_alguna_vez = false;
                s_seleccion_pendiente = true;
                if (!wifi_escaneo_iniciar()) {
                    wifi_seleccionar_y_conectar();
                }
            } else if (++s_cand_idx < s_cand_n) {
                wifi_probar_candidata();
            } else {
                ESP_LOGW(TAG, "Ninguna red guardada respondio, pasando a aprovisionamiento");
                wifi_iniciar_ap();
            }
            return;
        }
        s_reintentos++;
        ESP_LOGI(TAG, "Reintentando conexion STA (%d)", s_reintentos);
        wifi_cambiar_estado(SRV_WIFI_CONECTANDO);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        if (!s_conectado_alguna_vez) {
            srv_wifi_redes_promover(s_cand[s_cand_idx]);
        }
        s_reintentos = 0;
        s_conectado_alguna_vez = true;
        wifi_cambiar_estado(SRV_WIFI_CONECTADO);
        ESP_LOGI(TAG, "Conectado, IP obtenida");
    }
}

static void wifi_iniciar_ap(void)
{
    wifi_cambiar_estado(SRV_WIFI_APROVISIONANDO);

    esp_wifi_stop();

    wifi_config_t ap_config = {
        .ap = {
            .ssid = CONFIG_AP_SSID,
            .ssid_len = strlen(CONFIG_AP_SSID),
            .password = CONFIG_AP_CLAVE,
            .max_connection = WIFI_AP_MAX_CLIENTES,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    esp_netif_ip_info_t ip_info;
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err == ESP_OK) {
        err = esp_wifi_set_config(WIFI_IF_AP, &ap_config);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err == ESP_OK) {
        err = esp_netif_get_ip_info(s_ap_netif, &ip_info);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar el AP de aprovisionamiento: %s", esp_err_to_name(err));
        wifi_cambiar_estado(SRV_WIFI_DESCONECTADO);
        return;
    }

    ESP_LOGI(TAG, "Modo aprovisionamiento activo, AP=\"%s\", IP=" IPSTR, CONFIG_AP_SSID, IP2STR(&ip_info.ip));
    srv_portal_iniciar(ip_info.ip.addr);
    srv_dns_iniciar(ip_info.ip.addr);
    wifi_escaneo_iniciar();
    esp_timer_start_periodic(s_timer_retorno, WIFI_AP_RETORNO_PERIODO_US);
}

static void wifi_iniciar_sta(void)
{
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar la estacion WiFi: %s", esp_err_to_name(err));
        wifi_cambiar_estado(SRV_WIFI_DESCONECTADO);
    }
}

esp_err_t srv_wifi_iniciar(srv_wifi_cb_t al_cambiar)
{
    s_al_cambiar = al_cambiar;
    s_escaneo_mutex = xSemaphoreCreateMutex();
    if (s_escaneo_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = wifi_timer_retorno_cb,
        .name = "wifi_ap_retorno",
    };
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    esp_err_t err = srv_wifi_redes_iniciar();
    if (err == ESP_OK) {
        err = esp_netif_init();
    }
    if (err == ESP_OK) {
        err = esp_event_loop_create_default();
    }
    if (err == ESP_OK) {
        esp_netif_create_default_wifi_sta();
        s_ap_netif = esp_netif_create_default_wifi_ap();
        err = esp_timer_create(&timer_args, &s_timer_retorno);
    }
    if (err == ESP_OK) {
        err = esp_wifi_init(&cfg);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_evento_handler, NULL);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_evento_handler, NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar el stack WiFi: %s", esp_err_to_name(err));
        return err;
    }
    s_iniciado = true;
    esp_wifi_set_ps(s_bajo_consumo ? WIFI_PS_MAX_MODEM : WIFI_PS_MIN_MODEM);

    uint8_t guardadas = srv_wifi_redes_cantidad();
    if (guardadas > 0) {
        ESP_LOGI(TAG, "%u red(es) guardada(s), buscando la de mejor senal", guardadas);
        wifi_iniciar_sta();
    } else {
        ESP_LOGI(TAG, "Sin credenciales guardadas, iniciando aprovisionamiento");
        wifi_iniciar_ap();
    }

    return ESP_OK;
}

srv_wifi_estado_t srv_wifi_estado(void)
{
    return s_estado;
}

esp_err_t srv_wifi_rssi(int8_t *rssi)
{
    wifi_ap_record_t ap;

    if (s_estado != SRV_WIFI_CONECTADO) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = esp_wifi_sta_get_ap_info(&ap);
    if (err == ESP_OK) {
        *rssi = ap.rssi;
    }
    return err;
}

void srv_wifi_ahorro_energia(bool bajo_consumo)
{
    s_bajo_consumo = bajo_consumo;
    if (s_iniciado) {
        esp_wifi_set_ps(bajo_consumo ? WIFI_PS_MAX_MODEM : WIFI_PS_MIN_MODEM);
        ESP_LOGI(TAG, "Ahorro de energia WiFi: %s", bajo_consumo ? "maximo" : "minimo");
    }
}

void srv_wifi_escanear(void)
{
    wifi_escaneo_iniciar();
}

uint8_t srv_wifi_escaneo_copiar(srv_wifi_ap_t *aps, uint8_t max, bool *en_curso)
{
    xSemaphoreTake(s_escaneo_mutex, portMAX_DELAY);
    uint8_t n = (s_escaneo_n < max) ? s_escaneo_n : max;
    memcpy(aps, s_escaneo, n * sizeof(srv_wifi_ap_t));
    xSemaphoreGive(s_escaneo_mutex);
    if (en_curso != NULL) {
        *en_curso = s_escaneando;
    }
    return n;
}
