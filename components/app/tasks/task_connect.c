#include "task_connect.h"

static void connect_init(void)
{

}

static void connect_run(void)
{

}

void task_connect(void *pvParameters)
{
    connect_init();

    while (1)
    {
        connect_run();

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}