#include "task_display.h"
#include "app_shared.h"
#include "drv_ssd1306.h"
#include "u8g2.h"
#include <stdio.h>

#define TASK_DISPLAY_RX_TIMEOUT_MS 200

typedef enum {
    DISPLAY_STATE_SIN_DATOS = 0,
    DISPLAY_STATE_ACTUALIZAR,
    DISPLAY_STATE_ERROR,
} display_state_t;

static display_state_t state;
static u8g2_t *u8g2;

static void display_init(void)
{
    state = DISPLAY_STATE_SIN_DATOS;

    u8g2 = drv_ssd1306_init();

    u8g2_ClearBuffer(u8g2);
    u8g2_SetFont(u8g2, u8g2_font_ncenB08_tr);
    u8g2_DrawStr(u8g2, 10, 20, "Proyecto ESP32");
    u8g2_DrawStr(u8g2, 10, 40, "Display OK");
    drv_ssd1306_update();
}

static const char *display_state_text(EventBits_t bits)
{
    if (bits & SYSTEM_STATE_BIT_ERROR) return "ERROR";
    if (bits & SYSTEM_STATE_BIT_REPOSO) return "REPOSO";
    return "ACTIVO";
}

static void display_draw_sensors(const sensor_data_t *data, EventBits_t bits)
{
    char line[32];

    u8g2_ClearBuffer(u8g2);
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);

    snprintf(line, sizeof(line), "Estado: %s", display_state_text(bits));
    u8g2_DrawStr(u8g2, 2, 9, line);
    u8g2_DrawHLine(u8g2, 0, 11, 128);

    snprintf(line, sizeof(line), "Temp: %6.2f C", data->temperatura_c);
    u8g2_DrawStr(u8g2, 2, 24, line);
    snprintf(line, sizeof(line), "pH:   %6.2f", data->ph);
    u8g2_DrawStr(u8g2, 2, 36, line);
    snprintf(line, sizeof(line), "TDS:  %6.2f V", data->tds_ppm);
    u8g2_DrawStr(u8g2, 2, 48, line);
    snprintf(line, sizeof(line), "Turb: %6.2f V", data->turbidez_ntu);
    u8g2_DrawStr(u8g2, 2, 60, line);

    drv_ssd1306_update();
}

static void display_draw_error(EventBits_t bits)
{
    char line[32];

    u8g2_ClearBuffer(u8g2);
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);

    snprintf(line, sizeof(line), "Estado: %s", display_state_text(bits));
    u8g2_DrawStr(u8g2, 2, 9, line);
    u8g2_DrawHLine(u8g2, 0, 11, 128);
    u8g2_DrawStr(u8g2, 2, 30, "Ver estado del sistema");

    drv_ssd1306_update();
}

static void display_run(void)
{
    sensor_data_t data;
    bool got_data = xQueueReceive(sensor_data_queue, &data, pdMS_TO_TICKS(TASK_DISPLAY_RX_TIMEOUT_MS)) == pdTRUE;
    EventBits_t bits = xEventGroupGetBits(system_state_event_group);

    if (bits & SYSTEM_STATE_BIT_ERROR) {
        state = DISPLAY_STATE_ERROR;
    } else if (got_data) {
        state = DISPLAY_STATE_ACTUALIZAR;
    } else {
        return;
    }

    switch (state) {
        case DISPLAY_STATE_SIN_DATOS:
            break;
        case DISPLAY_STATE_ACTUALIZAR:
            display_draw_sensors(&data, bits);
            break;
        case DISPLAY_STATE_ERROR:
            display_draw_error(bits);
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
