/**
 * @file task_display.c
 * @brief Tarea de administración del display OLED.
 *
 * Espera en display_queue_set (sensores, batería, conectividad y estado del sistema) y
 * redibuja solo cuando algo cambió. El timeout se usa únicamente mientras hay una
 * animación (pantalla de inicio o carga de batería); el resto del tiempo queda bloqueada.
 */

#include "task_display.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "msg_power.h"
#include "msg_connect.h"
#include "msg_sistema.h"
#include "task_system.h"
#include "drv_oled.h"
#include "u8g2.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

#define TASK_DISPLAY_SPLASH_STEP_MS    80
#define TASK_DISPLAY_SPLASH_MIN_MS     3000 /* duración mínima de la pantalla de inicio */
#define TASK_DISPLAY_CHARGE_STEP_MS    500

#define DISPLAY_W           128
#define DISPLAY_H           64
#define DISPLAY_BAR_SEP_Y   11
#define DISPLAY_TILE_W      64
#define DISPLAY_TILE_TOP_Y  12
#define DISPLAY_TILE_BOT_Y  38
#define DISPLAY_TILE_SEP_Y  37
#define DISPLAY_LABEL_DY    7
#define DISPLAY_VALUE_DY    24
#define DISPLAY_BAR_BASE_Y  10

#define DISPLAY_WIFI_X      1
#define DISPLAY_WIFI_Y      2
#define DISPLAY_WIFI_W      15
#define DISPLAY_WIFI_H      8

#define DISPLAY_TAG_X       22

#define DISPLAY_BAT_X       110
#define DISPLAY_BAT_Y       2
#define DISPLAY_BAT_W       16
#define DISPLAY_BAT_H       8
#define DISPLAY_BAT_FILL_W  (DISPLAY_BAT_W - 4)
#define DISPLAY_BAT_STEP_W  3

#define DISPLAY_SPINNER_Y   42
#define DISPLAY_SPINNER_R   8
#define DISPLAY_SPINNER_LEN 78  /* ~110° (256 = 360°) */
#define DISPLAY_SPINNER_INC 14

#define DISPLAY_FONT_SMALL  u8g2_font_helvR08_tf
#define DISPLAY_FONT_LABEL  u8g2_font_tiny5_tf
#define DISPLAY_FONT_BAR    u8g2_font_helvB08_tr
#define DISPLAY_FONT_TITLE  u8g2_font_helvB10_tr
#define DISPLAY_FONT_VALUE  u8g2_font_helvB14_tn

static const char *TAG = "TASK_DISPLAY";

typedef enum {
    DISPLAY_STATE_SIN_DATOS = 0,
    DISPLAY_STATE_ACTUALIZAR,
    DISPLAY_STATE_ERROR,
} display_state_t;

static display_state_t state;
static u8g2_t *u8g2;

static sensor_data_t sensor;
static power_event_t power;
static connect_event_t conn;
static bool have_sensor;
static bool have_power;
static bool have_conn;
static system_state_t sys_state = SYSTEM_STATE_ACTIVO;
static TickType_t splash_start;
static uint8_t charge_step;

/* abanico WiFi 15x8: contorno y relleno completo, bit 14 = columna izquierda */
static const uint16_t wifi_outline[DISPLAY_WIFI_H] = {
    0x07F0, 0x180C, 0x1004, 0x0808, 0x0410, 0x0220, 0x0140, 0x0080,
};
static const uint16_t wifi_fill[DISPLAY_WIFI_H] = {
    0x07F0, 0x1FFC, 0x1FFC, 0x0FF8, 0x07F0, 0x03E0, 0x01C0, 0x0080,
};
static const uint8_t wifi_fill_row[] = { DISPLAY_WIFI_H, 4, 2, 0 }; /* primera fila rellena por nivel */

static void display_text_centered(const char *s, int16_t cx, int16_t y)
{
    u8g2_DrawUTF8(u8g2, cx - u8g2_GetUTF8Width(u8g2, s) / 2, y, s);
}

static void display_draw_splash(uint8_t angle)
{
    const int16_t cx = DISPLAY_W / 2;
    uint8_t end = angle + DISPLAY_SPINNER_LEN;

    u8g2_ClearBuffer(u8g2);
    u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
    display_text_centered("MEDIDOR", cx, 11);
    display_text_centered("INICIANDO", cx, 64);
    u8g2_SetFont(u8g2, DISPLAY_FONT_TITLE);
    display_text_centered("Calidad de agua", cx, 26);

    u8g2_DrawArc(u8g2, cx, DISPLAY_SPINNER_Y, DISPLAY_SPINNER_R, angle, end);
    u8g2_DrawArc(u8g2, cx, DISPLAY_SPINNER_Y, DISPLAY_SPINNER_R - 1, angle, end);
    drv_oled_actualizar();
}

static bool display_init(void)
{
    state = DISPLAY_STATE_SIN_DATOS;

    u8g2 = drv_oled_iniciar();
    if (u8g2 == NULL) {
        ESP_LOGE(TAG, "Error al inicializar el display: la tarea finaliza");
        return false;
    }

    u8g2_SetFontMode(u8g2, 1);
    display_draw_splash(0);
    splash_start = xTaskGetTickCount();
    return true;
}

static void display_draw_wifi(void)
{
    const int16_t x = DISPLAY_WIFI_X, y = DISPLAY_WIFI_Y;

    if (have_conn && conn.aprovisionando) {
        u8g2_SetFont(u8g2, DISPLAY_FONT_BAR);
        u8g2_DrawStr(u8g2, x, DISPLAY_BAR_BASE_Y, "AP");
        return;
    }

    bool ok = have_conn && conn.conectado;
    uint8_t nivel = ok ? conn.senal : 0;
    if (nivel > 3) {
        nivel = 3;
    }
    for (int16_t j = 0; j < DISPLAY_WIFI_H; j++) {
        uint16_t row = j >= wifi_fill_row[nivel] ? wifi_fill[j] : wifi_outline[j];
        for (int16_t i = 0; i < DISPLAY_WIFI_W; i++) {
            if (row & (1u << (DISPLAY_WIFI_W - 1 - i))) {
                u8g2_DrawPixel(u8g2, x + i, y + j);
            }
        }
    }

    if (!ok) {
        u8g2_SetDrawColor(u8g2, 0);
        u8g2_DrawBox(u8g2, x + 10, y + 2, 7, 6);
        u8g2_SetDrawColor(u8g2, 1);
        u8g2_DrawLine(u8g2, x + 11, y + 3, x + 15, y + 7);
        u8g2_DrawLine(u8g2, x + 15, y + 3, x + 11, y + 7);
    }
}

static bool display_charging(void)
{
    return have_power && power.valid && power.present && power.charging && power.battery_percent < 100;
}

static void display_draw_battery(void)
{
    const int16_t x = DISPLAY_BAT_X, y = DISPLAY_BAT_Y;
    char txt[8];

    if (!(have_power && power.valid && power.present)) {
        return;
    }

    u8g2_DrawFrame(u8g2, x, y, DISPLAY_BAT_W, DISPLAY_BAT_H);
    u8g2_DrawBox(u8g2, x + DISPLAY_BAT_W, y + 2, 2, DISPLAY_BAT_H - 4);

    uint8_t w = (uint8_t)((power.battery_percent * DISPLAY_BAT_FILL_W + 50) / 100);
    if (display_charging()) {
        w = charge_step * DISPLAY_BAT_STEP_W;
    }
    if (w > 0) {
        u8g2_DrawBox(u8g2, x + 2, y + 2, w, DISPLAY_BAT_H - 4);
    }

    snprintf(txt, sizeof(txt), "%u%%", power.battery_percent);
    u8g2_SetFont(u8g2, DISPLAY_FONT_BAR);
    u8g2_DrawStr(u8g2, x - 3 - u8g2_GetStrWidth(u8g2, txt), DISPLAY_BAR_BASE_Y, txt);
}

/* avanza la animación de carga de vacío a lleno y vuelve a empezar */
static void display_charge_advance(void)
{
    if (charge_step * DISPLAY_BAT_STEP_W >= DISPLAY_BAT_FILL_W) {
        charge_step = 0;
    } else {
        charge_step++;
    }
}

static void display_draw_state_tag(void)
{
    if (sys_state != SYSTEM_STATE_BAT_BAJA) {
        return;
    }

    const char *tag = "BAT BAJA";
    u8g2_SetFont(u8g2, DISPLAY_FONT_BAR);
    int16_t w = u8g2_GetStrWidth(u8g2, tag) + 6;
    int16_t x = DISPLAY_TAG_X;

    u8g2_DrawBox(u8g2, x, 0, w, DISPLAY_BAR_SEP_Y);
    u8g2_SetDrawColor(u8g2, 0);
    u8g2_DrawStr(u8g2, x + 3, DISPLAY_BAR_BASE_Y, tag);
    u8g2_SetDrawColor(u8g2, 1);
}

static void display_draw_tile(int16_t x, int16_t y, const char *label, const char *unit,
                              bool valid, const char *fmt, float value)
{
    char txt[12];

    u8g2_SetFont(u8g2, DISPLAY_FONT_LABEL);
    u8g2_DrawUTF8(u8g2, x + 3, y + DISPLAY_LABEL_DY, label);
    u8g2_DrawUTF8(u8g2, x + DISPLAY_TILE_W - 3 - u8g2_GetUTF8Width(u8g2, unit), y + DISPLAY_LABEL_DY, unit);

    if (valid) {
        snprintf(txt, sizeof(txt), fmt, value);
    } else {
        strcpy(txt, "--");
    }
    u8g2_SetFont(u8g2, DISPLAY_FONT_VALUE);
    display_text_centered(txt, x + DISPLAY_TILE_W / 2, y + DISPLAY_VALUE_DY);
}

static void display_draw_main(void)
{
    u8g2_ClearBuffer(u8g2);

    display_draw_wifi();
    display_draw_state_tag();
    display_draw_battery();

    u8g2_DrawHLine(u8g2, 0, DISPLAY_BAR_SEP_Y, DISPLAY_W);
    u8g2_DrawHLine(u8g2, 0, DISPLAY_TILE_SEP_Y, DISPLAY_W);
    u8g2_DrawVLine(u8g2, DISPLAY_TILE_W - 1, DISPLAY_TILE_TOP_Y + 1, DISPLAY_H - DISPLAY_TILE_TOP_Y - 1);

    display_draw_tile(0, DISPLAY_TILE_TOP_Y, "pH", "", sensor.valid_ph, "%.2f", sensor.ph);
    display_draw_tile(DISPLAY_TILE_W, DISPLAY_TILE_TOP_Y, "TEMP", "°C", sensor.valid_temp, "%.1f", sensor.temperatura_c);
    display_draw_tile(0, DISPLAY_TILE_BOT_Y, "TDS", "ppm", sensor.valid_tds, "%.0f", sensor.tds_ppm);
    display_draw_tile(DISPLAY_TILE_W, DISPLAY_TILE_BOT_Y, "TURB", "NTU", sensor.valid_ntu, "%.0f", sensor.turbidez_ntu);

    drv_oled_actualizar();
}

static void display_draw_error(void)
{
    const int16_t cx = DISPLAY_W / 2;

    u8g2_ClearBuffer(u8g2);

    u8g2_DrawTriangle(u8g2, cx, 2, cx - 13, 25, cx + 14, 25);
    u8g2_SetDrawColor(u8g2, 0);
    u8g2_DrawBox(u8g2, cx - 1, 9, 3, 9);
    u8g2_DrawBox(u8g2, cx - 1, 20, 3, 3);
    u8g2_SetDrawColor(u8g2, 1);

    u8g2_SetFont(u8g2, DISPLAY_FONT_TITLE);
    display_text_centered("ERROR", cx, 43);
    u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
    display_text_centered("Falla de lectura ADC", cx, 54);
    display_text_centered("Revisar ADS1115", cx, 64);

    drv_oled_actualizar();
}

/**
 * @brief Recibe el mensaje del miembro del set que se activó.
 * @return true si cambió algo que se muestra.
 */
static bool display_recibir(QueueSetMemberHandle_t miembro)
{
    if (miembro == sensor_data_queue) {
        if (xQueueReceive(sensor_data_queue, &sensor, 0) == pdTRUE) {
            have_sensor = true;
            return true;
        }
    } else if (miembro == power_event_display_queue) {
        if (xQueueReceive(power_event_display_queue, &power, 0) == pdTRUE) {
            have_power = true;
            return true;
        }
    } else if (miembro == connect_event_queue) {
        connect_event_t c;
        if (xQueueReceive(connect_event_queue, &c, 0) == pdTRUE) {
            bool changed = !have_conn || c.conectado != conn.conectado ||
                           c.aprovisionando != conn.aprovisionando || c.senal != conn.senal;
            conn = c;
            have_conn = true;
            return changed;
        }
    } else if (miembro == system_state_display_queue) {
        system_state_t st;
        if (xQueueReceive(system_state_display_queue, &st, 0) == pdTRUE) {
            bool changed = st != sys_state;
            sys_state = st;
            return changed;
        }
    }
    return false;
}

/**
 * @brief Tiempo máximo de bloqueo: el paso de la animación activa, o indefinido si no hay.
 */
static TickType_t display_espera(void)
{
    if (state == DISPLAY_STATE_SIN_DATOS) {
        return pdMS_TO_TICKS(TASK_DISPLAY_SPLASH_STEP_MS);
    }
    if (state == DISPLAY_STATE_ACTUALIZAR && display_charging()) {
        return pdMS_TO_TICKS(TASK_DISPLAY_CHARGE_STEP_MS);
    }
    return portMAX_DELAY;
}

static void display_run(void)
{
    bool changed = display_recibir(xQueueSelectFromSet(display_queue_set, display_espera()));

    display_state_t prev = state;
    if (sys_state == SYSTEM_STATE_ERROR) {
        state = DISPLAY_STATE_ERROR;
    } else if (have_sensor &&
               xTaskGetTickCount() - splash_start >= pdMS_TO_TICKS(TASK_DISPLAY_SPLASH_MIN_MS)) {
        state = DISPLAY_STATE_ACTUALIZAR;
    } else {
        state = DISPLAY_STATE_SIN_DATOS;
    }

    if (state == DISPLAY_STATE_SIN_DATOS) {
        static uint8_t angle;
        static TickType_t last_step;
        TickType_t now = xTaskGetTickCount();
        if (now - last_step >= pdMS_TO_TICKS(TASK_DISPLAY_SPLASH_STEP_MS)) {
            last_step = now;
            angle -= DISPLAY_SPINNER_INC;
            display_draw_splash(angle);
        }
        return;
    }

    static TickType_t last_charge;
    TickType_t now = xTaskGetTickCount();
    if (!display_charging()) {
        charge_step = 0;
    } else if (now - last_charge >= pdMS_TO_TICKS(TASK_DISPLAY_CHARGE_STEP_MS)) {
        last_charge = now;
        display_charge_advance();
        changed = true;
    }

    if (!changed && state == prev) {
        return;
    }

    switch (state) {
        case DISPLAY_STATE_SIN_DATOS:
            break;
        case DISPLAY_STATE_ACTUALIZAR:
            display_draw_main();
            break;
        case DISPLAY_STATE_ERROR:
            if (prev != DISPLAY_STATE_ERROR) {
                display_draw_error();
            }
            break;
    }
}

void task_display(void *pvParameters)
{
    if (!display_init()) {
        system_reportar_salud(SALUD_BIT_FALLA_DISPLAY, true);
        vTaskDelete(NULL);
        return;
    }

    while (1) {
        display_run();
    }
}
