#include "task_display.h"
#include "app_shared.h"
#include "app_display.h"

#define TASK_DISPLAY_RX_TIMEOUT_MS 200

typedef enum {
    DISPLAY_STATE_SIN_DATOS = 0,
    DISPLAY_STATE_ACTUALIZAR,
    DISPLAY_STATE_ERROR,
} display_state_t;

static display_state_t state;

static void display_init(void)
{
    state = DISPLAY_STATE_SIN_DATOS;
    app_display_init();
    app_display_welcome();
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
            app_display_show_sensors(&data);
            break;
        case DISPLAY_STATE_ERROR:
            app_display_show_value("ERROR", 0);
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
