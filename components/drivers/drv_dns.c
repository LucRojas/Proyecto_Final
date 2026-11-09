/**
 * @file drv_dns.c
 * @brief Implementación del servidor DNS del portal cautivo.
 *
 * @author Luciano Rojas
 * @date 2026-11-09
 */

#include "drv_dns.h"

#include <string.h>

#include "esp_log.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DRV_DNS";

#define DNS_PORT          53
#define DNS_MAX_LEN       512
#define DNS_HEADER_LEN    12
#define DNS_ANSWER_LEN    16
#define DNS_TTL_S         60
#define DNS_TASK_STACK    3072
#define DNS_TASK_PRIO     4

static uint32_t s_ip_addr;
static TaskHandle_t s_task = NULL;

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
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "No se pudo abrir el puerto %d", DNS_PORT);
        close(sock);
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Servidor DNS cautivo activo");

    uint8_t buf[DNS_MAX_LEN];
    while (1) {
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
}

esp_err_t drv_dns_start(uint32_t ip_addr)
{
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_ip_addr = ip_addr;
    if (xTaskCreate(dns_task, "dns_captive", DNS_TASK_STACK, NULL, DNS_TASK_PRIO, &s_task) != pdPASS) {
        s_task = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
