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
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DRV_WIFI";

#define WIFI_MAX_RETRY   5
#define WIFI_AP_SSID     "ESP32-Setup"
#define WIFI_AP_PASS     "esp32setup"
#define WIFI_NVS_NAMESPACE "wifi_cfg"
#define WIFI_SSID_MAX_LEN 32
#define WIFI_PASS_MAX_LEN 64

extern const uint8_t drv_wifi_portal_html_start[] asm("_binary_drv_wifi_portal_html_start");
extern const uint8_t drv_wifi_portal_html_end[]   asm("_binary_drv_wifi_portal_html_end");
extern const uint8_t drv_wifi_success_html_start[] asm("_binary_drv_wifi_success_html_start");
extern const uint8_t drv_wifi_success_html_end[]   asm("_binary_drv_wifi_success_html_end");

static volatile drv_wifi_status_t s_status = DRV_WIFI_STATUS_DESCONECTADO;
static int s_retry_count = 0;
static bool s_ever_connected = false;
static httpd_handle_t s_http_server = NULL;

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

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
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
    char body[320];
    int received = httpd_req_recv(req, body, sizeof(body) - 1);
    if (received <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    body[received] = '\0';

    char raw_ssid[WIFI_SSID_MAX_LEN + 1] = { 0 };
    char raw_pass[WIFI_PASS_MAX_LEN + 1] = { 0 };
    httpd_query_key_value(body, "ssid", raw_ssid, sizeof(raw_ssid));
    httpd_query_key_value(body, "password", raw_pass, sizeof(raw_pass));

    char ssid[WIFI_SSID_MAX_LEN + 1] = { 0 };
    char pass[WIFI_PASS_MAX_LEN + 1] = { 0 };
    url_decode(ssid, raw_ssid);
    url_decode(pass, raw_pass);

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

static void http_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&s_http_server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor HTTP de aprovisionamiento");
        return;
    }

    httpd_uri_t uri_get = { .uri = "/", .method = HTTP_GET, .handler = portal_get_handler };
    httpd_uri_t uri_save = { .uri = "/save", .method = HTTP_POST, .handler = portal_save_handler };
    httpd_register_uri_handler(s_http_server, &uri_get);
    httpd_register_uri_handler(s_http_server, &uri_save);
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

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Modo aprovisionamiento activo, AP=\"%s\", IP=192.168.4.1", WIFI_AP_SSID);
    http_server_start();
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
    esp_netif_create_default_wifi_ap();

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
