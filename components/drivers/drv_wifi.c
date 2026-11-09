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
#include "drv_dns.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "DRV_WIFI";

#define WIFI_MAX_RETRY   5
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

extern const uint8_t drv_wifi_portal_html_start[] asm("_binary_drv_wifi_portal_html_start");
extern const uint8_t drv_wifi_portal_html_end[]   asm("_binary_drv_wifi_portal_html_end");
extern const uint8_t drv_wifi_success_html_start[] asm("_binary_drv_wifi_success_html_start");
extern const uint8_t drv_wifi_success_html_end[]   asm("_binary_drv_wifi_success_html_end");

static volatile drv_wifi_status_t s_status = DRV_WIFI_STATUS_DESCONECTADO;
static int s_retry_count = 0;
static bool s_ever_connected = false;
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

static esp_err_t wifi_load_credentials(char *ssid, size_t ssid_len, char *pass, size_t pass_len)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_get_str(handle, "ssid", ssid, &ssid_len);
    if (err == ESP_OK) {
        size_t pl = pass_len;
        err = nvs_get_str(handle, "pass", pass, &pl);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            pass[0] = '\0';
            err = ESP_OK;
        }
    }

    nvs_close(handle);
    return err;
}

static esp_err_t wifi_save_credentials(const char *ssid, const char *pass)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_str(handle, "ssid", ssid);
    if (err == ESP_OK) {
        err = nvs_set_str(handle, "pass", pass);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}

static void wifi_start_ap(void);

static void wifi_scan_start(void)
{
    if (s_scanning) {
        return;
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
    } else {
        ESP_LOGW(TAG, "No se pudo iniciar el escaneo: %s", esp_err_to_name(err));
    }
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

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_SCAN_DONE) {
        wifi_scan_done();
        return;
    }
    if (s_status == DRV_WIFI_STATUS_APROVISIONANDO) {
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
        s_status = DRV_WIFI_STATUS_CONECTANDO;
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (!s_ever_connected && s_retry_count >= WIFI_MAX_RETRY) {
            ESP_LOGW(TAG, "Se agotaron los reintentos (%d), pasando a aprovisionamiento", WIFI_MAX_RETRY);
            wifi_start_ap();
            return;
        }
        s_retry_count++;
        ESP_LOGI(TAG, "Reintentando conexion STA (%d/%d)", s_retry_count, WIFI_MAX_RETRY);
        s_status = DRV_WIFI_STATUS_CONECTANDO;
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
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

static esp_err_t portal_save_handler(httpd_req_t *req)
{
    char body[WIFI_SAVE_BODY_MAX + 1];
    if (req->content_len == 0 || req->content_len > WIFI_SAVE_BODY_MAX) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Formulario invalido");
        return ESP_FAIL;
    }

    size_t total = 0;
    while (total < req->content_len) {
        int r = httpd_req_recv(req, body + total, req->content_len - total);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
        total += r;
    }
    body[total] = '\0';

    char ssid[WIFI_SSID_MAX_LEN * WIFI_URLENC_FACTOR + 1] = { 0 };
    char pass[WIFI_PASS_MAX_LEN * WIFI_URLENC_FACTOR + 1] = { 0 };
    if (httpd_query_key_value(body, "ssid", ssid, sizeof(ssid)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID invalido");
        return ESP_FAIL;
    }
    esp_err_t qerr = httpd_query_key_value(body, "password", pass, sizeof(pass));
    if (qerr != ESP_OK && qerr != ESP_ERR_NOT_FOUND) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password invalido");
        return ESP_FAIL;
    }

    url_decode(ssid, ssid);
    url_decode(pass, pass);

    size_t ssid_len = strlen(ssid);
    if (ssid_len == 0 || ssid_len > WIFI_SSID_MAX_LEN || strlen(pass) > WIFI_PASS_MAX_LEN) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Longitud de SSID o password fuera de rango");
        return ESP_FAIL;
    }

    esp_err_t err = wifi_save_credentials(ssid, pass);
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
    httpd_register_uri_handler(s_http_server, &uri_get);
    httpd_uri_t uri_scan = { .uri = "/scan", .method = HTTP_GET, .handler = portal_scan_handler };
    httpd_register_uri_handler(s_http_server, &uri_save);
    httpd_register_uri_handler(s_http_server, &uri_scan);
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

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    esp_netif_ip_info_t ip_info;
    ESP_ERROR_CHECK(esp_netif_get_ip_info(s_ap_netif, &ip_info));
    snprintf(s_portal_url, sizeof(s_portal_url), "http://" IPSTR "/", IP2STR(&ip_info.ip));

    ESP_LOGI(TAG, "Modo aprovisionamiento activo, AP=\"%s\", portal=%s", WIFI_AP_SSID, s_portal_url);
    http_server_start();
    drv_dns_start(ip_info.ip.addr);
    wifi_scan_start();
}

static void wifi_start_sta(const char *ssid, const char *pass)
{
    wifi_config_t sta_config = { 0 };
    strlcpy((char *)sta_config.sta.ssid, ssid, sizeof(sta_config.sta.ssid));
    strlcpy((char *)sta_config.sta.password, pass, sizeof(sta_config.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

esp_err_t drv_wifi_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();

    s_scan_mutex = xSemaphoreCreateMutex();
    if (s_scan_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    char ssid[WIFI_SSID_MAX_LEN + 1] = { 0 };
    char pass[WIFI_PASS_MAX_LEN + 1] = { 0 };
    if (wifi_load_credentials(ssid, sizeof(ssid), pass, sizeof(pass)) == ESP_OK) {
        ESP_LOGI(TAG, "Credenciales encontradas, intentando conexion STA");
        wifi_start_sta(ssid, pass);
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
