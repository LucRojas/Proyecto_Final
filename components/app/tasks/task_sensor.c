#include "task_sensor.h"

static void sensor_init(void)
{

}

static void sensor_run(void)
{

}

void task_sensor(void *pvParameters)
{
    sensor_init();

    while (1)
    {
        sensor_run();

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}