#include "task_display.h"

static void display_init(void)
{

}

static void display_run(void)
{

}

void task_display(void *pvParameters)
{
    display_init();

    while (1)
    {
        display_run();

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}