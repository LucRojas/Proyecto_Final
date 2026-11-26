/**
 * @file srv_portal.c
 * @brief Portal web de aprovisionamiento.
 *
 * @author Luciano Rojas
 * @date 2026-08
 */

#include "srv_portal.h"
#include "srv_wifi.h"

#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "SRV_PORTAL";

#define PORTAL_URLENC_FACTOR 3    /* un carácter codificado como %XX ocupa 3 */
#define PORTAL_GUARDAR_MAX   384  /* cuerpo máximo de POST /save */
#define PORTAL_REINICIO_MS   2000 /* margen para que el celular reciba la confirmación */

extern const uint8_t portal_html_start[] asm("_binary_srv_portal_html_start");
extern const uint8_t portal_html_end[] asm("_binary_srv_portal_html_end");
extern const uint8_t guardado_html_start[] asm("_binary_srv_portal_guardado_html_start");
extern const uint8_t guardado_html_end[] asm("_binary_srv_portal_guardado_html_end");

static httpd_handle_t s_servidor = NULL;
static char s_url[32];

static esp_err_t portal_pagina_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)portal_html_start, portal_html_end - portal_html_start);
    return ESP_OK;
}

/* application/x-www-form-urlencoded: '+' es espacio y %XX un byte. httpd_query_key_value no lo
 * decodifica. Se puede usar con dst == src. */
static void portal_url_decodificar(char *dst, const char *src)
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

static bool portal_leer_formulario(httpd_req_t *req, char *cuerpo, size_t tam)
{
    if (req->content_len == 0 || req->content_len >= tam) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Formulario invalido");
        return false;
    }

    size_t total = 0;
    while (total < req->content_len) {
        int r = httpd_req_recv(req, cuerpo + total, req->content_len - total);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            httpd_resp_send_500(req);
            return false;
        }
        total += r;
    }
    cuerpo[total] = '\0';
    return true;
}

static bool portal_leer_ssid(httpd_req_t *req, const char *cuerpo, char *ssid, size_t tam)
{
    if (httpd_query_key_value(cuerpo, "ssid", ssid, tam) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID invalido");
        return false;
    }
    portal_url_decodificar(ssid, ssid);
    size_t len = strlen(ssid);
    if (len == 0 || len > SRV_WIFI_SSID_MAX_LEN) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID fuera de rango");
        return false;
    }
    return true;
}

static esp_err_t portal_guardar_handler(httpd_req_t *req)
{
    char cuerpo[PORTAL_GUARDAR_MAX + 1];
    if (!portal_leer_formulario(req, cuerpo, sizeof(cuerpo))) {
        return ESP_FAIL;
    }

    char ssid[SRV_WIFI_SSID_MAX_LEN * PORTAL_URLENC_FACTOR + 1] = { 0 };
    char clave[SRV_WIFI_CLAVE_MAX_LEN * PORTAL_URLENC_FACTOR + 1] = { 0 };
    if (!portal_leer_ssid(req, cuerpo, ssid, sizeof(ssid))) {
        return ESP_FAIL;
    }
    esp_err_t qerr = httpd_query_key_value(cuerpo, "password", clave, sizeof(clave));
    if (qerr != ESP_OK && qerr != ESP_ERR_NOT_FOUND) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password invalido");
        return ESP_FAIL;
    }

    portal_url_decodificar(clave, clave);
    if (strlen(clave) > SRV_WIFI_CLAVE_MAX_LEN) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password fuera de rango");
        return ESP_FAIL;
    }

    esp_err_t err = srv_wifi_redes_agregar(ssid, clave);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error guardando credenciales: %s", esp_err_to_name(err));
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Credenciales guardadas, reiniciando...");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)guardado_html_start, guardado_html_end - guardado_html_start);

    vTaskDelay(pdMS_TO_TICKS(PORTAL_REINICIO_MS));
    esp_restart();
    return ESP_OK;
}

static void portal_json_escapar(char *dst, size_t tam, const char *src)
{
    size_t pos = strlen(dst);
    for (; *src && pos + 7 < tam; src++) {
        unsigned char c = (unsigned char)*src;
        if (c == '"' || c == '\\') {
            dst[pos++] = '\\';
            dst[pos++] = c;
        } else if (c < 0x20) {
            pos += snprintf(&dst[pos], tam - pos, "\\u%04x", c);
        } else {
            dst[pos++] = c;
        }
    }
    dst[pos] = '\0';
}

static esp_err_t portal_escaneo_handler(httpd_req_t *req)
{
    char query[16];
    char val[4];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "refresh", val, sizeof(val)) == ESP_OK) {
        srv_wifi_escanear();
    }

    srv_wifi_ap_t aps[SRV_WIFI_ESCANEO_MAX];
    bool en_curso = false;
    uint8_t n = srv_wifi_escaneo_copiar(aps, SRV_WIFI_ESCANEO_MAX, &en_curso);

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char bloque[SRV_WIFI_SSID_MAX_LEN * 6 + 64]; /* peor caso: todos los caracteres como \uXXXX */
    snprintf(bloque, sizeof(bloque), "{\"scanning\":%s,\"aps\":[", en_curso ? "true" : "false");
    httpd_resp_sendstr_chunk(req, bloque);

    for (uint8_t i = 0; i < n; i++) {
        snprintf(bloque, sizeof(bloque), "%s{\"ssid\":\"", i ? "," : "");
        portal_json_escapar(bloque, sizeof(bloque), aps[i].ssid);
        size_t pos = strlen(bloque);
        snprintf(&bloque[pos], sizeof(bloque) - pos, "\",\"rssi\":%d,\"secure\":%s}", aps[i].rssi,
                 aps[i].segura ? "true" : "false");
        httpd_resp_sendstr_chunk(req, bloque);
    }

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t portal_guardadas_handler(httpd_req_t *req)
{
    char ssids[SRV_WIFI_REDES_MAX][SRV_WIFI_SSID_MAX_LEN + 1];
    uint8_t n = srv_wifi_redes_listar(ssids, SRV_WIFI_REDES_MAX);

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char bloque[SRV_WIFI_SSID_MAX_LEN * 6 + 16];
    snprintf(bloque, sizeof(bloque), "{\"max\":%d,\"nets\":[", SRV_WIFI_REDES_MAX);
    httpd_resp_sendstr_chunk(req, bloque);

    for (uint8_t i = 0; i < n; i++) {
        snprintf(bloque, sizeof(bloque), "%s\"", i ? "," : "");
        portal_json_escapar(bloque, sizeof(bloque), ssids[i]);
        strlcat(bloque, "\"", sizeof(bloque));
        httpd_resp_sendstr_chunk(req, bloque);
    }

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t portal_olvidar_handler(httpd_req_t *req)
{
    char cuerpo[SRV_WIFI_SSID_MAX_LEN * PORTAL_URLENC_FACTOR + 16];
    if (!portal_leer_formulario(req, cuerpo, sizeof(cuerpo))) {
        return ESP_FAIL;
    }

    char ssid[SRV_WIFI_SSID_MAX_LEN * PORTAL_URLENC_FACTOR + 1] = { 0 };
    if (!portal_leer_ssid(req, cuerpo, ssid, sizeof(ssid))) {
        return ESP_FAIL;
    }

    esp_err_t err = srv_wifi_redes_olvidar(ssid);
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

static esp_err_t portal_redirigir_handler(httpd_req_t *req, httpd_err_code_t err)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", s_url);
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

esp_err_t srv_portal_iniciar(uint32_t ip)
{
    if (s_servidor != NULL) {
        return ESP_OK;
    }

    esp_ip4_addr_t addr = { .addr = ip };
    snprintf(s_url, sizeof(s_url), "http://" IPSTR "/", IP2STR(&addr));

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true;
    esp_err_t err = httpd_start(&s_servidor, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor HTTP de aprovisionamiento: %s", esp_err_to_name(err));
        s_servidor = NULL;
        return err;
    }

    const httpd_uri_t rutas[] = {
        { .uri = "/", .method = HTTP_GET, .handler = portal_pagina_handler },
        { .uri = "/save", .method = HTTP_POST, .handler = portal_guardar_handler },
        { .uri = "/scan", .method = HTTP_GET, .handler = portal_escaneo_handler },
        { .uri = "/saved", .method = HTTP_GET, .handler = portal_guardadas_handler },
        { .uri = "/forget", .method = HTTP_POST, .handler = portal_olvidar_handler },
    };
    for (size_t i = 0; i < sizeof(rutas) / sizeof(rutas[0]); i++) {
        httpd_register_uri_handler(s_servidor, &rutas[i]);
    }
    httpd_register_err_handler(s_servidor, HTTPD_404_NOT_FOUND, portal_redirigir_handler);

    ESP_LOGI(TAG, "Portal activo en %s", s_url);
    return ESP_OK;
}

void srv_portal_detener(void)
{
    if (s_servidor != NULL) {
        httpd_stop(s_servidor);
        s_servidor = NULL;
    }
}
