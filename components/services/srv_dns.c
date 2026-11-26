/**
 * @file srv_dns.c
 * @brief DNS del portal cautivo.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "srv_dns.h"

#include <string.h>

#include "esp_log.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "SRV_DNS";

#define DNS_PUERTO          53
#define DNS_MAX_LEN         512
#define DNS_CABECERA_LEN    12
#define DNS_RESPUESTA_LEN   16
#define DNS_TTL_S           60
#define DNS_TAREA_STACK     3072
#define DNS_TAREA_PRIO      4
#define DNS_RX_TIMEOUT_MS   100 /* cota de la demora de srv_dns_detener() */
#define DNS_DETENER_PASO_MS 20

static uint32_t s_ip;
static volatile TaskHandle_t s_tarea = NULL;
static volatile bool s_activo = false;

/* Convierte la consulta en la respuesta sobre el mismo buffer (RFC 1035).
 * Devuelve el largo de la respuesta, o -1 si no se responde. */
static int dns_armar_respuesta(uint8_t *buf, int len)
{
    if (len < DNS_CABECERA_LEN) {
        return -1;
    }

    uint16_t flags = (buf[2] << 8) | buf[3];
    uint16_t qdcount = (buf[4] << 8) | buf[5];
    if ((flags & 0x8000) || qdcount != 1) { /* QR = 1: es una respuesta, no una consulta */
        return -1;
    }

    int pos = DNS_CABECERA_LEN;
    while (pos < len && buf[pos] != 0) {
        if ((buf[pos] & 0xC0) != 0) { /* nombre comprimido: no aparece en una consulta válida */
            return -1;
        }
        pos += buf[pos] + 1;
    }
    pos++;
    if (pos + 4 > len) {
        return -1;
    }

    uint16_t qtype = (buf[pos] << 8) | buf[pos + 1];
    uint16_t qclass = (buf[pos + 2] << 8) | buf[pos + 3];
    int fin = pos + 4;
    bool respuesta = (qtype == 1 && qclass == 1); /* tipo A, clase IN */

    buf[2] = 0x84 | (buf[2] & 0x01); /* QR = 1, AA = 1, se conserva RD */
    buf[3] = 0x80;                   /* RA = 1, RCODE = 0 */
    buf[6] = 0;                      /* ANCOUNT */
    buf[7] = respuesta ? 1 : 0;
    memset(&buf[8], 0, 4); /* NSCOUNT y ARCOUNT */

    if (!respuesta) {
        return fin;
    }
    if (fin + DNS_RESPUESTA_LEN > DNS_MAX_LEN) {
        return -1;
    }

    /* Registro de respuesta: puntero al nombre de la pregunta, tipo A, clase IN, TTL e IPv4. */
    uint8_t *a = &buf[fin];
    a[0] = 0xC0;
    a[1] = DNS_CABECERA_LEN;
    a[2] = 0x00;
    a[3] = 0x01;
    a[4] = 0x00;
    a[5] = 0x01;
    a[6] = 0;
    a[7] = 0;
    a[8] = 0;
    a[9] = DNS_TTL_S;
    a[10] = 0x00;
    a[11] = 0x04;
    memcpy(&a[12], &s_ip, 4);

    return fin + DNS_RESPUESTA_LEN;
}

static void dns_tarea(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "No se pudo crear el socket UDP");
        s_tarea = NULL;
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(DNS_PUERTO),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    struct timeval tv = { .tv_sec = 0, .tv_usec = DNS_RX_TIMEOUT_MS * 1000 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "No se pudo abrir el puerto %d", DNS_PUERTO);
        close(sock);
        s_tarea = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Servidor DNS cautivo activo");

    uint8_t buf[DNS_MAX_LEN];
    while (s_activo) {
        struct sockaddr_in cliente;
        socklen_t cliente_len = sizeof(cliente);
        int len = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&cliente, &cliente_len);
        if (len <= 0) {
            continue;
        }

        int respuesta_len = dns_armar_respuesta(buf, len);
        if (respuesta_len > 0) {
            sendto(sock, buf, respuesta_len, 0, (struct sockaddr *)&cliente, cliente_len);
        }
    }

    close(sock);
    ESP_LOGI(TAG, "Servidor DNS cautivo detenido");
    s_tarea = NULL;
    vTaskDelete(NULL);
}

esp_err_t srv_dns_iniciar(uint32_t ip)
{
    if (s_tarea != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_ip = ip;
    s_activo = true;
    if (xTaskCreate(dns_tarea, "dns_captive", DNS_TAREA_STACK, NULL, DNS_TAREA_PRIO,
                    (TaskHandle_t *)&s_tarea) != pdPASS) {
        s_activo = false;
        s_tarea = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void srv_dns_detener(void)
{
    s_activo = false;
    for (int i = 0; i < 2 * DNS_RX_TIMEOUT_MS / DNS_DETENER_PASO_MS && s_tarea != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(DNS_DETENER_PASO_MS));
    }
}
