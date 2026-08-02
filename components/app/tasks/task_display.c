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

    drv_ssd1306_clear();
    u8g2_SetFont(u8g2, u8g2_font_ncenB08_tr);
    u8g2_DrawStr(u8g2, 10, 20, "Proyecto ESP32");
    u8g2_DrawStr(u8g2, 10, 40, "Display OK");
    drv_ssd1306_update();
}

static void display_draw_sensors(const sensor_data_t *data)
{
    char line1[32];
    char line2[32];
    char line3[32];
    char line4[32];

    snprintf(line1, sizeof(line1), "Temp: %.2f C", data->temperatura_c);
    snprintf(line2, sizeof(line2), "pH:   %.2f", data->ph);
    snprintf(line3, sizeof(line3), "TDS:  %.2f V", data->tds_ppm);
    snprintf(line4, sizeof(line4), "Turb: %.2f V", data->turbidez_ntu);

    drv_ssd1306_clear();
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(u8g2, 5, 12, line1);
    u8g2_DrawStr(u8g2, 5, 28, line2);
    u8g2_DrawStr(u8g2, 5, 44, line3);
    u8g2_DrawStr(u8g2, 5, 60, line4);
    drv_ssd1306_update();
}

static void display_draw_error(void)
{
    drv_ssd1306_clear();
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(u8g2, 5, 20, "ERROR");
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
            display_draw_sensors(&data);
            break;
        case DISPLAY_STATE_ERROR:
            display_draw_error();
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
