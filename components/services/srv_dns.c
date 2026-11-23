/**
 * @file srv_dns.c
 * @brief Implementación del servidor DNS del portal cautivo.
 *
 * @author Luciano Rojas
 * @date 2026-11-09
 */

#include "srv_dns.h"

#include <string.h>

#include "esp_log.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "SRV_DNS";

#define DNS_PORT          53
#define DNS_MAX_LEN       512
#define DNS_HEADER_LEN    12
#define DNS_ANSWER_LEN    16
#define DNS_TTL_S         60
#define DNS_TASK_STACK    3072
#define DNS_TASK_PRIO     4
#define DNS_RX_TIMEOUT_MS 100  /* cota de la demora de srv_dns_detener() */
#define DNS_STOP_POLL_MS  20

static uint32_t s_ip_addr;
static volatile TaskHandle_t s_task = NULL;
static volatile bool s_running = false;

static int dns_build_response(uint8_t *buf, int len)
{
    if (len < DNS_HEADER_LEN) {
        return -1;
    }

    uint16_t flags   = (buf[2] << 8) | buf[3];
    uint16_t qdcount = (buf[4] << 8) | buf[5];
    if ((flags & 0x8000) || qdcount != 1) {
        return -1;
    }

    int pos = DNS_HEADER_LEN;
    while (pos < len && buf[pos] != 0) {
        if ((buf[pos] & 0xC0) != 0) {
            return -1;
        }
        pos += buf[pos] + 1;
    }
    pos++;
    if (pos + 4 > len) {
        return -1;
    }

    uint16_t qtype  = (buf[pos] << 8) | buf[pos + 1];
    uint16_t qclass = (buf[pos + 2] << 8) | buf[pos + 3];
    int end = pos + 4;
    bool answer = (qtype == 1 && qclass == 1);

    buf[2] = 0x84 | (buf[2] & 0x01);
    buf[3] = 0x80;
    buf[6] = 0;
    buf[7] = answer ? 1 : 0;
    memset(&buf[8], 0, 4);

    if (!answer) {
        return end;
    }
    if (end + DNS_ANSWER_LEN > DNS_MAX_LEN) {
        return -1;
    }

    uint8_t *a = &buf[end];
    a[0] = 0xC0; a[1] = DNS_HEADER_LEN;
    a[2] = 0x00; a[3] = 0x01;
    a[4] = 0x00; a[5] = 0x01;
    a[6] = 0; a[7] = 0; a[8] = 0; a[9] = DNS_TTL_S;
    a[10] = 0x00; a[11] = 0x04;
    memcpy(&a[12], &s_ip_addr, 4);

    return end + DNS_ANSWER_LEN;
}

static void dns_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "No se pudo crear el socket UDP");
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(DNS_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    struct timeval tv = { .tv_sec = 0, .tv_usec = DNS_RX_TIMEOUT_MS * 1000 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "No se pudo abrir el puerto %d", DNS_PORT);
        close(sock);
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Servidor DNS cautivo activo");

    uint8_t buf[DNS_MAX_LEN];
    while (s_running) {
        struct sockaddr_in client;
        socklen_t client_len = sizeof(client);
        int len = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&client, &client_len);
        if (len <= 0) {
            continue;
        }

        int resp_len = dns_build_response(buf, len);
        if (resp_len > 0) {
            sendto(sock, buf, resp_len, 0, (struct sockaddr *)&client, client_len);
        }
    }

    close(sock);
    ESP_LOGI(TAG, "Servidor DNS cautivo detenido");
    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t srv_dns_iniciar(uint32_t ip_addr)
{
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_ip_addr = ip_addr;
    s_running = true;
    if (xTaskCreate(dns_task, "dns_captive", DNS_TASK_STACK, NULL, DNS_TASK_PRIO, (TaskHandle_t *)&s_task) != pdPASS) {
        s_running = false;
        s_task = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void srv_dns_detener(void)
{
    s_running = false;
    for (int i = 0; i < 2 * DNS_RX_TIMEOUT_MS / DNS_STOP_POLL_MS && s_task != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(DNS_STOP_POLL_MS));
    }
}
