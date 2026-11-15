/**
 * @file task_display.c
 * @brief Tarea de administración del display OLED.
 */

#include "task_display.h"
#include "app_shared.h"
#include "drv_ssd1306.h"
#include "u8g2.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

#define TASK_DISPLAY_RX_TIMEOUT_MS     200
#define TASK_DISPLAY_SPLASH_STEP_MS    80
#define TASK_DISPLAY_SPLASH_MIN_MS     3000 /* duración mínima de la pantalla de inicio */

#define DISPLAY_W           128
#define DISPLAY_H           64
#define DISPLAY_BAR_SEP_Y   11
#define DISPLAY_TILE_W      64
#define DISPLAY_TILE_TOP_Y  12
#define DISPLAY_TILE_BOT_Y  38
#define DISPLAY_TILE_SEP_Y  37
#define DISPLAY_LABEL_DY    7
#define DISPLAY_VALUE_DY    23

#define DISPLAY_BAT_X       110
#define DISPLAY_BAT_Y       1
#define DISPLAY_BAT_W       16
#define DISPLAY_BAT_H       8

#define DISPLAY_SPINNER_Y   42
#define DISPLAY_SPINNER_R   8
#define DISPLAY_SPINNER_LEN 78  /* ~110° (256 = 360°) */
#define DISPLAY_SPINNER_INC 14

#define DISPLAY_FONT_SMALL  u8g2_font_5x7_tf
#define DISPLAY_FONT_VALUE  u8g2_font_helvB14_tn
#define DISPLAY_FONT_TITLE  u8g2_font_helvB10_tr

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
static TickType_t splash_start;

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
    display_text_centered("MEDIDOR", cx, 10);
    display_text_centered("INICIANDO", cx, 62);
    u8g2_SetFont(u8g2, DISPLAY_FONT_TITLE);
    display_text_centered("Calidad de agua", cx, 26);

    u8g2_DrawArc(u8g2, cx, DISPLAY_SPINNER_Y, DISPLAY_SPINNER_R, angle, end);
    u8g2_DrawArc(u8g2, cx, DISPLAY_SPINNER_Y, DISPLAY_SPINNER_R - 1, angle, end);
    drv_ssd1306_update();
}

static void display_init(void)
{
    state = DISPLAY_STATE_SIN_DATOS;

    u8g2 = drv_ssd1306_init();
    if (u8g2 == NULL) {
        ESP_LOGE(TAG, "Error al inicializar el display");
        return;
    }

    u8g2_SetFontMode(u8g2, 1);
    display_draw_splash(0);
    splash_start = xTaskGetTickCount();
}

static void display_draw_wifi(void)
{
    const int16_t x = 1, base = 9;

    if (have_conn && conn.aprovisionando) {
        u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
        u8g2_DrawStr(u8g2, x, base - 1, "AP");
        return;
    }

    bool ok = have_conn && conn.conectado;
    for (int i = 0; i < 4; i++) {
        int16_t h = 2 + 2 * i;
        if (ok || i == 0) {
            u8g2_DrawBox(u8g2, x + 3 * i, base - h, 2, h);
        } else {
            u8g2_DrawBox(u8g2, x + 3 * i, base - 1, 2, 1);
        }
    }
    if (!ok) {
        u8g2_DrawLine(u8g2, x, base - 9, x + 11, base - 1);
    }
}

static void display_draw_battery(void)
{
    const int16_t x = DISPLAY_BAT_X, y = DISPLAY_BAT_Y;
    bool present = have_power && power.valid && power.present;
    char txt[8];

    u8g2_DrawFrame(u8g2, x, y, DISPLAY_BAT_W, DISPLAY_BAT_H);
    u8g2_DrawBox(u8g2, x + DISPLAY_BAT_W, y + 2, 2, DISPLAY_BAT_H - 4);

    if (have_power && power.charging) {
        u8g2_DrawTriangle(u8g2, x + 9, y + 1, x + 4, y + 5, x + 8, y + 5);
        u8g2_DrawTriangle(u8g2, x + 7, y + 3, x + 11, y + 3, x + 6, y + 7);
    } else if (present) {
        uint8_t w = (uint8_t)((power.battery_percent * (DISPLAY_BAT_W - 4) + 50) / 100);
        if (w > 0) {
            u8g2_DrawBox(u8g2, x + 2, y + 2, w, DISPLAY_BAT_H - 4);
        }
    }

    if (present) {
        snprintf(txt, sizeof(txt), "%u%%", power.battery_percent);
    } else {
        strcpy(txt, "--");
    }
    u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
    u8g2_DrawStr(u8g2, x - 3 - u8g2_GetStrWidth(u8g2, txt), y + 7, txt);
}

static void display_draw_state_tag(EventBits_t bits)
{
    if (!(bits & SYSTEM_STATE_BIT_BAT_BAJA)) {
        return;
    }

    const char *tag = "BAT BAJA";
    u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
    int16_t w = u8g2_GetStrWidth(u8g2, tag) + 6;
    int16_t x = (DISPLAY_W - w) / 2;

    u8g2_DrawBox(u8g2, x, 0, w, 10);
    u8g2_SetDrawColor(u8g2, 0);
    u8g2_DrawStr(u8g2, x + 3, 8, tag);
    u8g2_SetDrawColor(u8g2, 1);
}

static void display_draw_tile(int16_t x, int16_t y, const char *label, const char *unit,
                              bool valid, const char *fmt, float value)
{
    char txt[12];

    u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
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

static void display_draw_main(EventBits_t bits)
{
    u8g2_ClearBuffer(u8g2);

    display_draw_wifi();
    display_draw_state_tag(bits);
    display_draw_battery();

    u8g2_DrawHLine(u8g2, 0, DISPLAY_BAR_SEP_Y, DISPLAY_W);
    u8g2_DrawHLine(u8g2, 0, DISPLAY_TILE_SEP_Y, DISPLAY_W);
    u8g2_DrawVLine(u8g2, DISPLAY_TILE_W - 1, DISPLAY_TILE_TOP_Y + 1, DISPLAY_H - DISPLAY_TILE_TOP_Y - 1);

    display_draw_tile(0, DISPLAY_TILE_TOP_Y, "pH", "", sensor.valid_ph, "%.2f", sensor.ph);
    display_draw_tile(DISPLAY_TILE_W, DISPLAY_TILE_TOP_Y, "TEMP", "°C", sensor.valid_temp, "%.1f", sensor.temperatura_c);
    display_draw_tile(0, DISPLAY_TILE_BOT_Y, "TDS", "ppm", sensor.valid_tds, "%.0f", sensor.tds_ppm);
    display_draw_tile(DISPLAY_TILE_W, DISPLAY_TILE_BOT_Y, "TURB", "NTU", sensor.valid_ntu, "%.0f", sensor.turbidez_ntu);

    drv_ssd1306_update();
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
    display_text_centered("ERROR", cx, 42);
    u8g2_SetFont(u8g2, DISPLAY_FONT_SMALL);
    display_text_centered("Falla de lectura ADC", cx, 54);
    display_text_centered("Revisar ADS1115", cx, 63);

    drv_ssd1306_update();
}

static bool display_poll(TickType_t timeout)
{
    bool changed = false;
    sensor_data_t s;
    power_event_t p;
    connect_event_t c;

    if (xQueueReceive(sensor_data_queue, &s, timeout) == pdTRUE) {
        sensor = s;
        have_sensor = true;
        changed = true;
    }
    if (xQueueReceive(power_event_display_queue, &p, 0) == pdTRUE) {
        power = p;
        have_power = true;
        changed = true;
    }
    if (xQueueReceive(connect_event_queue, &c, 0) == pdTRUE) {
        changed |= !have_conn || c.conectado != conn.conectado || c.aprovisionando != conn.aprovisionando;
        conn = c;
        have_conn = true;
    }
    return changed;
}

static void display_run(void)
{
    static EventBits_t last_bits;

    if (u8g2 == NULL) {
        return;
    }

    TickType_t timeout = pdMS_TO_TICKS(state == DISPLAY_STATE_SIN_DATOS ? TASK_DISPLAY_SPLASH_STEP_MS
                                                                        : TASK_DISPLAY_RX_TIMEOUT_MS);
    bool changed = display_poll(timeout);
    EventBits_t bits = xEventGroupGetBits(system_state_event_group) & SYSTEM_STATE_BIT_ALL;
    changed |= bits != last_bits;
    last_bits = bits;

    display_state_t prev = state;
    if (bits & SYSTEM_STATE_BIT_ERROR) {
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

    if (!changed && state == prev) {
        return;
    }

    switch (state) {
        case DISPLAY_STATE_SIN_DATOS:
            break;
        case DISPLAY_STATE_ACTUALIZAR:
            display_draw_main(bits);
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
    display_init();

    while (1) {
        display_run();
    }
}
