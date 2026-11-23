/**
 * @file drv_wifi.c
 * @brief Implementación del driver de conectividad WiFi con auto-aprovisionamiento.
 *
 * @author Luciano Rojas
 * @date 2026-08-01
 */

#include "drv_wifi.h"

#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "drv_dns.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "DRV_WIFI";

#define WIFI_MAX_RETRY_PER_NET 3
#define WIFI_MAX_SAVED   5
#define WIFI_AP_RETURN_PERIOD_US (60LL * 1000 * 1000)
#define WIFI_AP_SSID     "ESP32-Setup"
#define WIFI_AP_PASS     "esp32setup"
#define WIFI_NVS_NAMESPACE "wifi_cfg"
#define WIFI_SSID_MAX_LEN 32
#define WIFI_PASS_MAX_LEN 64
#define WIFI_URLENC_FACTOR 3
#define WIFI_SAVE_BODY_MAX 384
#define WIFI_SCAN_MAX_RAW  32
#define WIFI_SCAN_MAX_APS  20
#define WIFI_SCAN_ACTIVE_MAX_MS 80
#define WIFI_SCAN_HOME_DWELL_MS 100
#define WIFI_LISTEN_INTERVAL    3   /* beacons entre escuchas en modem-sleep máximo */

extern const uint8_t drv_wifi_portal_html_start[] asm("_binary_drv_wifi_portal_html_start");
extern const uint8_t drv_wifi_portal_html_end[]   asm("_binary_drv_wifi_portal_html_end");
extern const uint8_t drv_wifi_success_html_start[] asm("_binary_drv_wifi_success_html_start");
extern const uint8_t drv_wifi_success_html_end[]   asm("_binary_drv_wifi_success_html_end");

static volatile drv_wifi_status_t s_status = DRV_WIFI_STATUS_DESCONECTADO;
static int s_retry_count = 0;
static volatile bool s_select_pending = false;
static volatile bool s_return_check = false;
static esp_timer_handle_t s_return_timer = NULL;
static bool s_ever_connected = false;
static volatile bool s_initialized = false;
static volatile bool s_low_power = false;
static httpd_handle_t s_http_server = NULL;
static esp_netif_t *s_ap_netif = NULL;
static char s_portal_url[32];

typedef struct {
    char ssid[WIFI_SSID_MAX_LEN + 1];
    int8_t rssi;
    bool secure;
} wifi_scan_ap_t;

static wifi_scan_ap_t s_scan_aps[WIFI_SCAN_MAX_APS];
static uint8_t s_scan_count = 0;
static volatile bool s_scanning = false;
static SemaphoreHandle_t s_scan_mutex = NULL;

typedef struct {
    char ssid[WIFI_SSID_MAX_LEN + 1];
    char pass[WIFI_PASS_MAX_LEN + 1];
} wifi_net_t;

static wifi_net_t s_nets[WIFI_MAX_SAVED];
static uint8_t s_nets_count = 0;
static SemaphoreHandle_t s_nets_mutex = NULL;

static uint8_t s_cand[WIFI_MAX_SAVED];
static uint8_t s_cand_count = 0;
static uint8_t s_cand_idx = 0;
static uint8_t s_cand_seen = 0;

static esp_err_t wifi_nets_persist(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    if (s_nets_count > 0) {
        err = nvs_set_blob(handle, "nets", s_nets, s_nets_count * sizeof(wifi_net_t));
    } else {
        err = nvs_erase_key(handle, "nets");
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}

static void wifi_nets_load(void)
{
    s_nets_count = 0;

    nvs_handle_t handle;
    if (nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }

    size_t len = sizeof(s_nets);
    if (nvs_get_blob(handle, "nets", s_nets, &len) == ESP_OK && len % sizeof(wifi_net_t) == 0) {
        s_nets_count = len / sizeof(wifi_net_t);
        nvs_close(handle);
        return;
    }

    size_t ssid_len = sizeof(s_nets[0].ssid);
    if (nvs_get_str(handle, "ssid", s_nets[0].ssid, &ssid_len) == ESP_OK) {
        size_t pass_len = sizeof(s_nets[0].pass);
        if (nvs_get_str(handle, "pass", s_nets[0].pass, &pass_len) != ESP_OK) {
            s_nets[0].pass[0] = '\0';
        }
        s_nets_count = 1;
        nvs_erase_key(handle, "ssid");
        nvs_erase_key(handle, "pass");
        nvs_commit(handle);
        nvs_close(handle);
        wifi_nets_persist();
        ESP_LOGI(TAG, "Credenciales migradas al formato de multiples redes");
        return;
    }

    nvs_close(handle);
}

static int wifi_nets_find(const char *ssid)
{
    for (uint8_t i = 0; i < s_nets_count; i++) {
        if (strcmp(s_nets[i].ssid, ssid) == 0) {
            return i;
        }
    }
    return -1;
}

static void wifi_nets_remove_at(int idx)
{
    memmove(&s_nets[idx], &s_nets[idx + 1], (s_nets_count - idx - 1) * sizeof(wifi_net_t));
    s_nets_count--;
}

static void wifi_nets_push_front(const wifi_net_t *net)
{
    if (s_nets_count == WIFI_MAX_SAVED) {
        s_nets_count--;
    }
    memmove(&s_nets[1], &s_nets[0], s_nets_count * sizeof(wifi_net_t));
    s_nets[0] = *net;
    s_nets_count++;
}

static esp_err_t wifi_nets_add(const char *ssid, const char *pass)
{
    wifi_net_t net = { 0 };
    strlcpy(net.ssid, ssid, sizeof(net.ssid));
    strlcpy(net.pass, pass, sizeof(net.pass));

    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    int idx = wifi_nets_find(ssid);
    if (idx >= 0) {
        wifi_nets_remove_at(idx);
    }
    wifi_nets_push_front(&net);
    esp_err_t err = wifi_nets_persist();
    xSemaphoreGive(s_nets_mutex);
    return err;
}

static esp_err_t wifi_nets_forget(const char *ssid)
{
    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    int idx = wifi_nets_find(ssid);
    esp_err_t err = ESP_ERR_NOT_FOUND;
    if (idx >= 0) {
        wifi_nets_remove_at(idx);
        err = wifi_nets_persist();
    }
    xSemaphoreGive(s_nets_mutex);
    return err;
}

static void wifi_nets_promote(uint8_t idx)
{
    if (idx == 0) {
        return;
    }
    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    wifi_net_t net = s_nets[idx];
    wifi_nets_remove_at(idx);
    wifi_nets_push_front(&net);
    wifi_nets_persist();
    xSemaphoreGive(s_nets_mutex);
}

static void wifi_start_ap(void);
static void wifi_start_sta(void);

static bool wifi_scan_start(void)
{
    if (s_scanning) {
        return true;
    }

    wifi_scan_config_t cfg = {
        .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active.max = WIFI_SCAN_ACTIVE_MAX_MS,
        .home_chan_dwell_time = WIFI_SCAN_HOME_DWELL_MS,
    };
    esp_err_t err = esp_wifi_scan_start(&cfg, false);
    if (err == ESP_OK) {
        s_scanning = true;
        return true;
    }
    ESP_LOGW(TAG, "No se pudo iniciar el escaneo: %s", esp_err_to_name(err));
    return false;
}

static int wifi_scan_cmp_rssi(const void *a, const void *b)
{
    return ((const wifi_ap_record_t *)b)->rssi - ((const wifi_ap_record_t *)a)->rssi;
}

static void wifi_scan_done(void)
{
    uint16_t n = WIFI_SCAN_MAX_RAW;
    wifi_ap_record_t *records = calloc(n, sizeof(wifi_ap_record_t));
    if (records == NULL) {
        esp_wifi_clear_ap_list();
        s_scanning = false;
        return;
    }
    if (esp_wifi_scan_get_ap_records(&n, records) != ESP_OK) {
        n = 0;
    }
    qsort(records, n, sizeof(wifi_ap_record_t), wifi_scan_cmp_rssi);

    xSemaphoreTake(s_scan_mutex, portMAX_DELAY);
    s_scan_count = 0;
    for (uint16_t i = 0; i < n && s_scan_count < WIFI_SCAN_MAX_APS; i++) {
        const char *ssid = (const char *)records[i].ssid;
        if (ssid[0] == '\0') {
            continue;
        }
        bool dup = false;
        for (uint8_t j = 0; j < s_scan_count; j++) {
            if (strcmp(s_scan_aps[j].ssid, ssid) == 0) {
                dup = true;
                break;
            }
        }
        if (dup) {
            continue;
        }
        wifi_scan_ap_t *ap = &s_scan_aps[s_scan_count++];
        strlcpy(ap->ssid, ssid, sizeof(ap->ssid));
        ap->rssi = records[i].rssi;
        ap->secure = records[i].authmode != WIFI_AUTH_OPEN;
    }
    xSemaphoreGive(s_scan_mutex);

    free(records);
    s_scanning = false;
    ESP_LOGI(TAG, "Escaneo completo: %u redes", s_scan_count);
}

static void wifi_try_candidate(void)
{
    wifi_config_t sta_config = { 0 };
    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    const wifi_net_t *net = &s_nets[s_cand[s_cand_idx]];
    strlcpy((char *)sta_config.sta.ssid, net->ssid, sizeof(sta_config.sta.ssid));
    strlcpy((char *)sta_config.sta.password, net->pass, sizeof(sta_config.sta.password));
    xSemaphoreGive(s_nets_mutex);
    sta_config.sta.listen_interval = WIFI_LISTEN_INTERVAL;

    ESP_LOGI(TAG, "Intentando red guardada \"%s\" (%u/%u)", (const char *)sta_config.sta.ssid,
             s_cand_idx + 1, s_cand_count);
    s_retry_count = 0;
    s_status = DRV_WIFI_STATUS_CONECTANDO;
    esp_wifi_set_config(WIFI_IF_STA, &sta_config);
    esp_wifi_connect();
}

static void wifi_select_and_connect(void)
{
    s_select_pending = false;
    s_cand_count = 0;
    s_cand_idx = 0;
    bool used[WIFI_MAX_SAVED] = { 0 };

    xSemaphoreTake(s_scan_mutex, portMAX_DELAY);
    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    for (uint8_t i = 0; i < s_scan_count; i++) {
        int idx = wifi_nets_find(s_scan_aps[i].ssid);
        if (idx >= 0 && !used[idx]) {
            used[idx] = true;
            s_cand[s_cand_count++] = idx;
        }
    }
    s_cand_seen = s_cand_count;

    for (uint8_t i = 0; i < s_nets_count; i++) {
        if (!used[i]) {
            s_cand[s_cand_count++] = i;
        }
    }
    xSemaphoreGive(s_nets_mutex);
    xSemaphoreGive(s_scan_mutex);

    if (s_cand_count == 0) {
        wifi_start_ap();
        return;
    }
    wifi_try_candidate();
}

static bool wifi_saved_net_visible(void)
{
    bool found = false;
    xSemaphoreTake(s_scan_mutex, portMAX_DELAY);
    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    for (uint8_t i = 0; i < s_scan_count && !found; i++) {
        found = wifi_nets_find(s_scan_aps[i].ssid) >= 0;
    }
    xSemaphoreGive(s_nets_mutex);
    xSemaphoreGive(s_scan_mutex);
    return found;
}

static void wifi_leave_ap(void)
{
    ESP_LOGI(TAG, "Red guardada disponible, saliendo de aprovisionamiento");
    esp_timer_stop(s_return_timer);
    if (s_http_server != NULL) {
        httpd_stop(s_http_server);
        s_http_server = NULL;
    }
    drv_dns_stop();

    s_status = DRV_WIFI_STATUS_CONECTANDO;
    esp_wifi_stop();
    wifi_start_sta();
}

static void wifi_return_timer_cb(void *arg)
{
    if (s_status != DRV_WIFI_STATUS_APROVISIONANDO || s_nets_count == 0 || s_scanning) {
        return;
    }
    wifi_sta_list_t stations;
    if (esp_wifi_ap_get_sta_list(&stations) == ESP_OK && stations.num > 0) {
        return;
    }
    s_return_check = true;
    if (!wifi_scan_start()) {
        s_return_check = false;
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_SCAN_DONE) {
        wifi_scan_done();
        if (s_status == DRV_WIFI_STATUS_APROVISIONANDO) {
            if (s_return_check) {
                s_return_check = false;
                if (wifi_saved_net_visible()) {
                    wifi_leave_ap();
                }
            }
        } else if (s_select_pending) {
            wifi_select_and_connect();
        }
        return;
    }
    if (s_status == DRV_WIFI_STATUS_APROVISIONANDO) {
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        s_status = DRV_WIFI_STATUS_CONECTANDO;
        s_select_pending = true;
        if (!wifi_scan_start()) {
            wifi_select_and_connect();
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_select_pending) {
            return;
        }
        int max_retry = (s_ever_connected || s_cand_idx < s_cand_seen) ? WIFI_MAX_RETRY_PER_NET : 0;
        if (s_retry_count >= max_retry) {
            if (s_ever_connected) {
                ESP_LOGW(TAG, "Se perdio la red, buscando redes guardadas");
                s_ever_connected = false;
                s_select_pending = true;
                if (!wifi_scan_start()) {
                    wifi_select_and_connect();
                }
            } else if (++s_cand_idx < s_cand_count) {
                wifi_try_candidate();
            } else {
                ESP_LOGW(TAG, "Ninguna red guardada respondio, pasando a aprovisionamiento");
                wifi_start_ap();
            }
            return;
        }
        s_retry_count++;
        ESP_LOGI(TAG, "Reintentando conexion STA (%d)", s_retry_count);
        s_status = DRV_WIFI_STATUS_CONECTANDO;
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        if (!s_ever_connected) {
            wifi_nets_promote(s_cand[s_cand_idx]);
            s_cand[s_cand_idx] = 0;
        }
        s_retry_count = 0;
        s_ever_connected = true;
        s_status = DRV_WIFI_STATUS_CONECTADO;
        ESP_LOGI(TAG, "Conectado, IP obtenida");
    }
}

static esp_err_t portal_get_handler(httpd_req_t *req)
{
    size_t len = drv_wifi_portal_html_end - drv_wifi_portal_html_start;
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)drv_wifi_portal_html_start, len);
    return ESP_OK;
}

static void url_decode(char *dst, const char *src)
{
    while (*src) {
        if (*src == '+') {
            *dst++ = ' ';
            src++;
        } else if (*src == '%' && src[1] && src[2]) {
            char hex[3] = { src[1], src[2], '\0' };
            *dst++ = (char)strtol(hex, NULL, 16);
            src += 3;
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
}

static bool portal_read_form(httpd_req_t *req, char *body, size_t body_size)
{
    if (req->content_len == 0 || req->content_len >= body_size) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Formulario invalido");
        return false;
    }

    size_t total = 0;
    while (total < req->content_len) {
        int r = httpd_req_recv(req, body + total, req->content_len - total);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            httpd_resp_send_500(req);
            return false;
        }
        total += r;
    }
    body[total] = '\0';
    return true;
}

static bool portal_get_ssid(httpd_req_t *req, const char *body, char *ssid, size_t ssid_size)
{
    if (httpd_query_key_value(body, "ssid", ssid, ssid_size) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID invalido");
        return false;
    }
    url_decode(ssid, ssid);
    size_t len = strlen(ssid);
    if (len == 0 || len > WIFI_SSID_MAX_LEN) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID fuera de rango");
        return false;
    }
    return true;
}

static esp_err_t portal_save_handler(httpd_req_t *req)
{
    char body[WIFI_SAVE_BODY_MAX + 1];
    if (!portal_read_form(req, body, sizeof(body))) {
        return ESP_FAIL;
    }

    char ssid[WIFI_SSID_MAX_LEN * WIFI_URLENC_FACTOR + 1] = { 0 };
    char pass[WIFI_PASS_MAX_LEN * WIFI_URLENC_FACTOR + 1] = { 0 };
    if (!portal_get_ssid(req, body, ssid, sizeof(ssid))) {
        return ESP_FAIL;
    }
    esp_err_t qerr = httpd_query_key_value(body, "password", pass, sizeof(pass));
    if (qerr != ESP_OK && qerr != ESP_ERR_NOT_FOUND) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password invalido");
        return ESP_FAIL;
    }

    url_decode(pass, pass);
    if (strlen(pass) > WIFI_PASS_MAX_LEN) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password fuera de rango");
        return ESP_FAIL;
    }

    esp_err_t err = wifi_nets_add(ssid, pass);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error guardando credenciales: %s", esp_err_to_name(err));
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Credenciales guardadas, reiniciando...");
    size_t success_len = drv_wifi_success_html_end - drv_wifi_success_html_start;
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)drv_wifi_success_html_start, success_len);

    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_restart();
    return ESP_OK;
}

static void json_append_escaped(char *dst, size_t dst_len, const char *src)
{
    size_t pos = strlen(dst);
    for (; *src && pos + 7 < dst_len; src++) {
        unsigned char c = (unsigned char)*src;
        if (c == '"' || c == '\\') {
            dst[pos++] = '\\';
            dst[pos++] = c;
        } else if (c < 0x20) {
            pos += snprintf(&dst[pos], dst_len - pos, "\\u%04x", c);
        } else {
            dst[pos++] = c;
        }
    }
    dst[pos] = '\0';
}

static esp_err_t portal_scan_handler(httpd_req_t *req)
{
    char query[16];
    char val[4];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "refresh", val, sizeof(val)) == ESP_OK) {
        wifi_scan_start();
    }

    wifi_scan_ap_t aps[WIFI_SCAN_MAX_APS];
    xSemaphoreTake(s_scan_mutex, portMAX_DELAY);
    uint8_t count = s_scan_count;
    memcpy(aps, s_scan_aps, count * sizeof(wifi_scan_ap_t));
    xSemaphoreGive(s_scan_mutex);

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char chunk[WIFI_SSID_MAX_LEN * 6 + 64];
    snprintf(chunk, sizeof(chunk), "{\"scanning\":%s,\"aps\":[", s_scanning ? "true" : "false");
    httpd_resp_sendstr_chunk(req, chunk);

    for (uint8_t i = 0; i < count; i++) {
        snprintf(chunk, sizeof(chunk), "%s{\"ssid\":\"", i ? "," : "");
        json_append_escaped(chunk, sizeof(chunk), aps[i].ssid);
        size_t pos = strlen(chunk);
        snprintf(&chunk[pos], sizeof(chunk) - pos, "\",\"rssi\":%d,\"secure\":%s}",
                 aps[i].rssi, aps[i].secure ? "true" : "false");
        httpd_resp_sendstr_chunk(req, chunk);
    }

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t portal_saved_handler(httpd_req_t *req)
{
    char ssids[WIFI_MAX_SAVED][WIFI_SSID_MAX_LEN + 1];
    xSemaphoreTake(s_nets_mutex, portMAX_DELAY);
    uint8_t count = s_nets_count;
    for (uint8_t i = 0; i < count; i++) {
        strlcpy(ssids[i], s_nets[i].ssid, sizeof(ssids[i]));
    }
    xSemaphoreGive(s_nets_mutex);

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char chunk[WIFI_SSID_MAX_LEN * 6 + 16];
    snprintf(chunk, sizeof(chunk), "{\"max\":%d,\"nets\":[", WIFI_MAX_SAVED);
    httpd_resp_sendstr_chunk(req, chunk);

    for (uint8_t i = 0; i < count; i++) {
        snprintf(chunk, sizeof(chunk), "%s\"", i ? "," : "");
        json_append_escaped(chunk, sizeof(chunk), ssids[i]);
        strlcat(chunk, "\"", sizeof(chunk));
        httpd_resp_sendstr_chunk(req, chunk);
    }

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t portal_forget_handler(httpd_req_t *req)
{
    char body[WIFI_SSID_MAX_LEN * WIFI_URLENC_FACTOR + 16];
    if (!portal_read_form(req, body, sizeof(body))) {
        return ESP_FAIL;
    }

    char ssid[WIFI_SSID_MAX_LEN * WIFI_URLENC_FACTOR + 1] = { 0 };
    if (!portal_get_ssid(req, body, ssid, sizeof(ssid))) {
        return ESP_FAIL;
    }

    esp_err_t err = wifi_nets_forget(ssid);
    if (err == ESP_ERR_NOT_FOUND) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Red no guardada");
        return ESP_FAIL;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error olvidando red: %s", esp_err_to_name(err));
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Red olvidada: \"%s\"", ssid);
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t portal_redirect_handler(httpd_req_t *req, httpd_err_code_t err)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", s_portal_url);
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

static void http_server_start(void)
{
    if (s_http_server != NULL) {
        return;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true;
    if (httpd_start(&s_http_server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor HTTP de aprovisionamiento");
        return;
    }

    httpd_uri_t uri_get = { .uri = "/", .method = HTTP_GET, .handler = portal_get_handler };
    httpd_uri_t uri_save = { .uri = "/save", .method = HTTP_POST, .handler = portal_save_handler };
    httpd_uri_t uri_scan = { .uri = "/scan", .method = HTTP_GET, .handler = portal_scan_handler };
    httpd_uri_t uri_saved = { .uri = "/saved", .method = HTTP_GET, .handler = portal_saved_handler };
    httpd_uri_t uri_forget = { .uri = "/forget", .method = HTTP_POST, .handler = portal_forget_handler };
    httpd_register_uri_handler(s_http_server, &uri_get);
    httpd_register_uri_handler(s_http_server, &uri_save);
    httpd_register_uri_handler(s_http_server, &uri_scan);
    httpd_register_uri_handler(s_http_server, &uri_saved);
    httpd_register_uri_handler(s_http_server, &uri_forget);
    httpd_register_err_handler(s_http_server, HTTPD_404_NOT_FOUND, portal_redirect_handler);
}

static void wifi_start_ap(void)
{
    s_status = DRV_WIFI_STATUS_APROVISIONANDO;

    esp_wifi_stop();

    wifi_config_t ap_config = {
        .ap = {
            .ssid = WIFI_AP_SSID,
            .ssid_len = strlen(WIFI_AP_SSID),
            .password = WIFI_AP_PASS,
            .max_connection = 4,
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
        s_status = DRV_WIFI_STATUS_DESCONECTADO;
        return;
    }
    snprintf(s_portal_url, sizeof(s_portal_url), "http://" IPSTR "/", IP2STR(&ip_info.ip));

    ESP_LOGI(TAG, "Modo aprovisionamiento activo, AP=\"%s\", portal=%s", WIFI_AP_SSID, s_portal_url);
    http_server_start();
    drv_dns_start(ip_info.ip.addr);
    wifi_scan_start();
    esp_timer_start_periodic(s_return_timer, WIFI_AP_RETURN_PERIOD_US);
}

static void wifi_start_sta(void)
{
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar la estacion WiFi: %s", esp_err_to_name(err));
        s_status = DRV_WIFI_STATUS_DESCONECTADO;
    }
}

esp_err_t drv_wifi_init(void)
{
    s_scan_mutex = xSemaphoreCreateMutex();
    s_nets_mutex = xSemaphoreCreateMutex();
    if (s_scan_mutex == NULL || s_nets_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = wifi_return_timer_cb,
        .name = "wifi_ap_return",
    };
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    esp_err_t err = esp_netif_init();
    if (err == ESP_OK) {
        err = esp_event_loop_create_default();
    }
    if (err == ESP_OK) {
        esp_netif_create_default_wifi_sta();
        s_ap_netif = esp_netif_create_default_wifi_ap();
        err = esp_timer_create(&timer_args, &s_return_timer);
    }
    if (err == ESP_OK) {
        err = esp_wifi_init(&cfg);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar el stack WiFi: %s", esp_err_to_name(err));
        return err;
    }
    s_initialized = true;
    esp_wifi_set_ps(s_low_power ? WIFI_PS_MAX_MODEM : WIFI_PS_MIN_MODEM);

    wifi_nets_load();
    if (s_nets_count > 0) {
        ESP_LOGI(TAG, "%u red(es) guardada(s), buscando la de mejor senal", s_nets_count);
        wifi_start_sta();
    } else {
        ESP_LOGI(TAG, "Sin credenciales guardadas, iniciando aprovisionamiento");
        wifi_start_ap();
    }

    return ESP_OK;
}

drv_wifi_status_t drv_wifi_get_status(void)
{
    return s_status;
}

esp_err_t drv_wifi_get_rssi(int8_t *rssi)
{
    wifi_ap_record_t ap;

    if (s_status != DRV_WIFI_STATUS_CONECTADO) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = esp_wifi_sta_get_ap_info(&ap);
    if (err == ESP_OK) {
        *rssi = ap.rssi;
    }
    return err;
}

void drv_wifi_set_power_save(bool low_power)
{
    s_low_power = low_power;
    if (s_initialized) {
        esp_wifi_set_ps(low_power ? WIFI_PS_MAX_MODEM : WIFI_PS_MIN_MODEM);
        ESP_LOGI(TAG, "Ahorro de energia WiFi: %s", low_power ? "maximo" : "minimo");
    }
}
