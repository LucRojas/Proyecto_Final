/**
 * @file task_display.c
 * @brief Tarea del display OLED: pantalla de inicio, principal y de error.
 *
 * Espera en g_set_display y redibuja solo si algo cambió. Usa timeout únicamente mientras hay
 * una animación (inicio o carga de batería); el resto del tiempo queda bloqueada.
 *
 * @author Luciano Rojas
 * @date 2026-07
 */

#include "task_display.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "msg_alim.h"
#include "msg_conexion.h"
#include "msg_sistema.h"
#include "task_sistema.h"
#include "drv_oled.h"
#include "u8g2.h"
#include "esp_log.h"

#include <stdio.h>
#include <string.h>

#define DISPLAY_INICIO_PASO_MS 80
#define DISPLAY_INICIO_MIN_MS  3000
#define DISPLAY_CARGA_PASO_MS  500

#define DISPLAY_ANCHO        128
#define DISPLAY_ALTO         64
#define DISPLAY_BARRA_SEP_Y  11
#define DISPLAY_CELDA_ANCHO  64
#define DISPLAY_CELDA_SUP_Y  12
#define DISPLAY_CELDA_INF_Y  38
#define DISPLAY_CELDA_SEP_Y  37
#define DISPLAY_ETIQUETA_DY  7
#define DISPLAY_VALOR_DY     24
#define DISPLAY_BARRA_BASE_Y 10

#define DISPLAY_WIFI_X     1
#define DISPLAY_WIFI_Y     2
#define DISPLAY_WIFI_ANCHO 15
#define DISPLAY_WIFI_ALTO  8

#define DISPLAY_AVISO_X 22

#define DISPLAY_BAT_X             110
#define DISPLAY_BAT_Y             2
#define DISPLAY_BAT_ANCHO         16
#define DISPLAY_BAT_ALTO          8
#define DISPLAY_BAT_RELLENO_ANCHO (DISPLAY_BAT_ANCHO - 4)
#define DISPLAY_BAT_PASO_ANCHO    3

#define DISPLAY_SPINNER_Y   42
#define DISPLAY_SPINNER_R   8
#define DISPLAY_SPINNER_LEN 78 /* ~110°: en u8g2 un giro completo son 256 */
#define DISPLAY_SPINNER_INC 14

#define DISPLAY_FUENTE_CHICA    u8g2_font_helvR08_tf
#define DISPLAY_FUENTE_ETIQUETA u8g2_font_tiny5_tf
#define DISPLAY_FUENTE_BARRA    u8g2_font_helvB08_tr
#define DISPLAY_FUENTE_TITULO   u8g2_font_helvB10_tr
#define DISPLAY_FUENTE_VALOR    u8g2_font_helvB14_tn

static const char *TAG = "TASK_DISPLAY";

typedef enum {
    DISPLAY_SIN_DATOS = 0,
    DISPLAY_ACTUALIZAR,
    DISPLAY_ERROR,
} display_estado_t;

static display_estado_t s_estado;
static u8g2_t *s_u8g2;

static msg_sensor_t s_sensor;
static msg_alim_t s_alim;
static msg_conexion_t s_conexion;
static bool s_hay_sensor;
static bool s_hay_alim;
static bool s_hay_conexion;
static sistema_estado_t s_estado_sistema = SISTEMA_ACTIVO;
static TickType_t s_inicio;
static uint8_t s_paso_carga;
static uint8_t s_angulo;         /* del spinner de inicio */
static TickType_t s_ultimo_paso; /* de la animación activa (inicio o carga) */

/* Ícono de WiFi de 15x8: contorno y relleno. El bit 14 es la columna izquierda. */
static const uint16_t WIFI_CONTORNO[DISPLAY_WIFI_ALTO] = {
    0x07F0, 0x180C, 0x1004, 0x0808, 0x0410, 0x0220, 0x0140, 0x0080,
};
static const uint16_t WIFI_RELLENO[DISPLAY_WIFI_ALTO] = {
    0x07F0, 0x1FFC, 0x1FFC, 0x0FF8, 0x07F0, 0x03E0, 0x01C0, 0x0080,
};
/* Fila desde la que se rellena el ícono, para cada nivel de señal (0 a 3). */
static const uint8_t WIFI_FILA_RELLENO[] = { DISPLAY_WIFI_ALTO, 4, 2, 0 };

static void display_texto_centrado(const char *s, int16_t cx, int16_t y)
{
    u8g2_DrawUTF8(s_u8g2, cx - u8g2_GetUTF8Width(s_u8g2, s) / 2, y, s);
}

static void display_dibujar_inicio(uint8_t angulo)
{
    const int16_t cx = DISPLAY_ANCHO / 2;
    uint8_t fin = angulo + DISPLAY_SPINNER_LEN;

    u8g2_ClearBuffer(s_u8g2);
    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_CHICA);
    display_texto_centrado("MEDIDOR", cx, 11);
    display_texto_centrado("INICIANDO", cx, 64);
    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_TITULO);
    display_texto_centrado("Calidad de agua", cx, 26);

    u8g2_DrawArc(s_u8g2, cx, DISPLAY_SPINNER_Y, DISPLAY_SPINNER_R, angulo, fin);
    u8g2_DrawArc(s_u8g2, cx, DISPLAY_SPINNER_Y, DISPLAY_SPINNER_R - 1, angulo, fin);
    drv_oled_update();
}

static bool display_iniciar(void)
{
    s_estado = DISPLAY_SIN_DATOS;

    s_u8g2 = drv_oled_init();
    if (s_u8g2 == NULL) {
        ESP_LOGE(TAG, "Error al inicializar el display: la tarea finaliza");
        return false;
    }

    u8g2_SetFontMode(s_u8g2, 1);
    display_dibujar_inicio(0);
    s_inicio = xTaskGetTickCount();
    return true;
}

static void display_dibujar_wifi(void)
{
    const int16_t x = DISPLAY_WIFI_X, y = DISPLAY_WIFI_Y;

    if (s_hay_conexion && s_conexion.aprovisionando) {
        u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_BARRA);
        u8g2_DrawStr(s_u8g2, x, DISPLAY_BARRA_BASE_Y, "AP");
        return;
    }

    bool ok = s_hay_conexion && s_conexion.conectado;
    uint8_t nivel = ok ? s_conexion.senal : 0;
    if (nivel > 3) {
        nivel = 3;
    }
    for (int16_t j = 0; j < DISPLAY_WIFI_ALTO; j++) {
        uint16_t fila = j >= WIFI_FILA_RELLENO[nivel] ? WIFI_RELLENO[j] : WIFI_CONTORNO[j];
        for (int16_t i = 0; i < DISPLAY_WIFI_ANCHO; i++) {
            if (fila & (1u << (DISPLAY_WIFI_ANCHO - 1 - i))) {
                u8g2_DrawPixel(s_u8g2, x + i, y + j);
            }
        }
    }

    if (!ok) {
        u8g2_SetDrawColor(s_u8g2, 0);
        u8g2_DrawBox(s_u8g2, x + 10, y + 2, 7, 6);
        u8g2_SetDrawColor(s_u8g2, 1);
        u8g2_DrawLine(s_u8g2, x + 11, y + 3, x + 15, y + 7);
        u8g2_DrawLine(s_u8g2, x + 15, y + 3, x + 11, y + 7);
    }
}

static bool display_cargando(void)
{
    return s_hay_alim && s_alim.valida && s_alim.bat_presente && s_alim.alim_externa &&
           s_alim.porcentaje_bat < 100;
}

static void display_dibujar_bateria(void)
{
    const int16_t x = DISPLAY_BAT_X, y = DISPLAY_BAT_Y;
    char txt[8];

    if (!(s_hay_alim && s_alim.valida && s_alim.bat_presente)) {
        return;
    }

    u8g2_DrawFrame(s_u8g2, x, y, DISPLAY_BAT_ANCHO, DISPLAY_BAT_ALTO);
    u8g2_DrawBox(s_u8g2, x + DISPLAY_BAT_ANCHO, y + 2, 2, DISPLAY_BAT_ALTO - 4);

    uint8_t w = (uint8_t)((s_alim.porcentaje_bat * DISPLAY_BAT_RELLENO_ANCHO + 50) / 100);
    if (display_cargando()) {
        w = s_paso_carga * DISPLAY_BAT_PASO_ANCHO;
    }
    if (w > 0) {
        u8g2_DrawBox(s_u8g2, x + 2, y + 2, w, DISPLAY_BAT_ALTO - 4);
    }

    snprintf(txt, sizeof(txt), "%u%%", s_alim.porcentaje_bat);
    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_BARRA);
    u8g2_DrawStr(s_u8g2, x - 3 - u8g2_GetStrWidth(s_u8g2, txt), DISPLAY_BARRA_BASE_Y, txt);
}

static void display_avanzar_carga(void)
{
    if (s_paso_carga * DISPLAY_BAT_PASO_ANCHO >= DISPLAY_BAT_RELLENO_ANCHO) {
        s_paso_carga = 0;
    } else {
        s_paso_carga++;
    }
}

static void display_dibujar_aviso(void)
{
    if (s_estado_sistema != SISTEMA_BAT_BAJA) {
        return;
    }

    const char *aviso = "BAT BAJA";
    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_BARRA);
    int16_t w = u8g2_GetStrWidth(s_u8g2, aviso) + 6;
    int16_t x = DISPLAY_AVISO_X;

    u8g2_DrawBox(s_u8g2, x, 0, w, DISPLAY_BARRA_SEP_Y);
    u8g2_SetDrawColor(s_u8g2, 0);
    u8g2_DrawStr(s_u8g2, x + 3, DISPLAY_BARRA_BASE_Y, aviso);
    u8g2_SetDrawColor(s_u8g2, 1);
}

static void display_dibujar_celda(int16_t x, int16_t y, const char *etiqueta, const char *unidad, bool valida,
                                  const char *fmt, float valor)
{
    char txt[12];

    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_ETIQUETA);
    u8g2_DrawUTF8(s_u8g2, x + 3, y + DISPLAY_ETIQUETA_DY, etiqueta);
    u8g2_DrawUTF8(s_u8g2, x + DISPLAY_CELDA_ANCHO - 3 - u8g2_GetUTF8Width(s_u8g2, unidad),
                  y + DISPLAY_ETIQUETA_DY, unidad);

    if (valida) {
        snprintf(txt, sizeof(txt), fmt, valor);
    } else {
        strcpy(txt, "--");
    }
    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_VALOR);
    display_texto_centrado(txt, x + DISPLAY_CELDA_ANCHO / 2, y + DISPLAY_VALOR_DY);
}

static void display_dibujar_principal(void)
{
    u8g2_ClearBuffer(s_u8g2);

    display_dibujar_wifi();
    display_dibujar_aviso();
    display_dibujar_bateria();

    u8g2_DrawHLine(s_u8g2, 0, DISPLAY_BARRA_SEP_Y, DISPLAY_ANCHO);
    u8g2_DrawHLine(s_u8g2, 0, DISPLAY_CELDA_SEP_Y, DISPLAY_ANCHO);
    u8g2_DrawVLine(s_u8g2, DISPLAY_CELDA_ANCHO - 1, DISPLAY_CELDA_SUP_Y + 1,
                   DISPLAY_ALTO - DISPLAY_CELDA_SUP_Y - 1);

    display_dibujar_celda(0, DISPLAY_CELDA_SUP_Y, "pH", "", s_sensor.valida_ph, "%.2f", s_sensor.ph);
    display_dibujar_celda(DISPLAY_CELDA_ANCHO, DISPLAY_CELDA_SUP_Y, "TEMP", "°C", s_sensor.valida_temp,
                          "%.1f", s_sensor.temperatura_c);
    /* Saturado: el valor es un mínimo. La fuente del valor es sólo numérica, el ">" va en la etiqueta */
    display_dibujar_celda(0, DISPLAY_CELDA_INF_Y, s_sensor.tds_saturado ? "TDS >" : "TDS", "ppm",
                          s_sensor.valida_tds, "%.0f", s_sensor.tds_ppm);
    display_dibujar_celda(DISPLAY_CELDA_ANCHO, DISPLAY_CELDA_INF_Y, "TURB", "NTU", s_sensor.valida_ntu,
                          "%.0f", s_sensor.turbidez_ntu);

    drv_oled_update();
}

static void display_dibujar_error(void)
{
    const int16_t cx = DISPLAY_ANCHO / 2;

    u8g2_ClearBuffer(s_u8g2);

    u8g2_DrawTriangle(s_u8g2, cx, 2, cx - 13, 25, cx + 14, 25);
    u8g2_SetDrawColor(s_u8g2, 0);
    u8g2_DrawBox(s_u8g2, cx - 1, 9, 3, 9);
    u8g2_DrawBox(s_u8g2, cx - 1, 20, 3, 3);
    u8g2_SetDrawColor(s_u8g2, 1);

    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_TITULO);
    display_texto_centrado("ERROR", cx, 43);
    u8g2_SetFont(s_u8g2, DISPLAY_FUENTE_CHICA);
    display_texto_centrado("Falla de lectura ADC", cx, 54);
    display_texto_centrado("Revisar ADS1115", cx, 64);

    drv_oled_update();
}

/* Devuelve true si cambió algo que se muestra. */
static bool display_recibir(QueueSetMemberHandle_t miembro)
{
    if (miembro == g_queue_sensor_display) {
        if (xQueueReceive(g_queue_sensor_display, &s_sensor, 0) == pdTRUE) {
            s_hay_sensor = true;
            return true;
        }
    } else if (miembro == g_queue_alim_display) {
        if (xQueueReceive(g_queue_alim_display, &s_alim, 0) == pdTRUE) {
            s_hay_alim = true;
            return true;
        }
    } else if (miembro == g_queue_conexion_display) {
        msg_conexion_t c;
        if (xQueueReceive(g_queue_conexion_display, &c, 0) == pdTRUE) {
            bool cambio = !s_hay_conexion || c.conectado != s_conexion.conectado ||
                          c.aprovisionando != s_conexion.aprovisionando || c.senal != s_conexion.senal;
            s_conexion = c;
            s_hay_conexion = true;
            return cambio;
        }
    } else if (miembro == g_queue_estado_display) {
        sistema_estado_t st;
        if (xQueueReceive(g_queue_estado_display, &st, 0) == pdTRUE) {
            bool cambio = st != s_estado_sistema;
            s_estado_sistema = st;
            return cambio;
        }
    }
    return false;
}

static TickType_t display_espera(void)
{
    if (s_estado == DISPLAY_SIN_DATOS) {
        return pdMS_TO_TICKS(DISPLAY_INICIO_PASO_MS);
    }
    if (s_estado == DISPLAY_ACTUALIZAR && display_cargando()) {
        return pdMS_TO_TICKS(DISPLAY_CARGA_PASO_MS);
    }
    return portMAX_DELAY;
}

static void display_ejecutar(void)
{
    bool cambio = display_recibir(xQueueSelectFromSet(g_set_display, display_espera()));

    display_estado_t anterior = s_estado;
    if (s_estado_sistema == SISTEMA_ERROR) {
        s_estado = DISPLAY_ERROR;
    } else if (s_hay_sensor && xTaskGetTickCount() - s_inicio >= pdMS_TO_TICKS(DISPLAY_INICIO_MIN_MS)) {
        s_estado = DISPLAY_ACTUALIZAR;
    } else {
        s_estado = DISPLAY_SIN_DATOS;
    }

    TickType_t ahora = xTaskGetTickCount();

    if (s_estado == DISPLAY_SIN_DATOS) {
        if (ahora - s_ultimo_paso >= pdMS_TO_TICKS(DISPLAY_INICIO_PASO_MS)) {
            s_ultimo_paso = ahora;
            s_angulo -= DISPLAY_SPINNER_INC;
            display_dibujar_inicio(s_angulo);
        }
        return;
    }

    if (!display_cargando()) {
        s_paso_carga = 0;
    } else if (ahora - s_ultimo_paso >= pdMS_TO_TICKS(DISPLAY_CARGA_PASO_MS)) {
        s_ultimo_paso = ahora;
        display_avanzar_carga();
        cambio = true;
    }

    if (s_estado == DISPLAY_ACTUALIZAR && (cambio || anterior != DISPLAY_ACTUALIZAR)) {
        display_dibujar_principal();
    } else if (s_estado == DISPLAY_ERROR && anterior != DISPLAY_ERROR) {
        display_dibujar_error();
    }
}

void task_display(void *pvParameters)
{
    if (!display_iniciar()) {
        sistema_estado_hw(SALUD_BIT_FALLA_DISPLAY, true);
        vTaskDelete(NULL);
        return;
    }

    while (1) {
        display_ejecutar();
    }
}
