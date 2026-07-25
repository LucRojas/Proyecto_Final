#include "task_system.h"

static void system_init(void)
{

}

static void system_run(void)
{

}

void task_system(void *pvParameters)
{
    system_init();

    while (1)
    {
        system_run();

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}