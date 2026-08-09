/**
 * @file task_power.c
 * @brief Tarea de administración de la alimentación del equipo.
 */

#include "task_power.h"

static void power_init(void)
{

}

static void power_run(void)
{

}

void task_power(void *pvParameters)
{
    power_init();

    while (1) {
        power_run();

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
