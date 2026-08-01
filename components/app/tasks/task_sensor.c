#include "task_sensor.h"
#include "app_shared.h"
#include "drv_ads1115.h"
#include "sens_ds18b20.h"
#include "sens_pH4502.h"
#include "sens_TDS.h"
#include "sens_turb0189.h"
#include "esp_log.h"

#define TASK_SENSOR_PERIOD_MS 2000

static const char *TAG = "TASK_SENSOR";

typedef enum {
    SENSOR_STATE_IDLE = 0,
    SENSOR_STATE_MEDIR,
    SENSOR_STATE_PROCESAR,
    SENSOR_STATE_PUBLICAR,
} sensor_state_t;

static sensor_state_t state;
static sensor_data_t working;
static sens_ds18b20_handle_t g_ds18b20_handle;

static void sensor_init(void)
{
    state = SENSOR_STATE_IDLE;

    drv_ads1115_init();

    sens_ds18b20_config_t config = {
        .gpio_pin = GPIO_NUM_4,
        .resolution = 12,
    };
    esp_err_t ret = sens_ds18b20_init(&config, &g_ds18b20_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar DS18B20: %s", esp_err_to_name(ret));
        g_ds18b20_handle = NULL;
    }
}

static void sensor_state_idle(void)
{
    vTaskDelay(pdMS_TO_TICKS(TASK_SENSOR_PERIOD_MS));

    EventBits_t bits = xEventGroupGetBits(system_state_event_group);
    if (bits & SYSTEM_STATE_BIT_ERROR) {
        return;
    }
    state = SENSOR_STATE_MEDIR;
}

static void sensor_state_medir(void)
{
    bool ok = true;

    if (g_ds18b20_handle == NULL ||
        sens_ds18b20_read_temperature(g_ds18b20_handle, &working.temperatura_c) != ESP_OK) {
        ok = false;
    }
    if (sens_pH4502_read(&working.ph) != ESP_OK) {
        ok = false;
    }
    if (sens_TDS_read_voltage(&working.tds_ppm) != ESP_OK) {
        ok = false;
    }
    if (sens_turb0189_read_voltage(&working.turbidez_ntu) != ESP_OK) {
        ok = false;
    }

    working.valid = ok;
    if (!ok) {
        ESP_LOGW(TAG, "Fallo en la lectura de al menos un sensor");
    }
    state = SENSOR_STATE_PROCESAR;
}

static void sensor_state_procesar(void)
{
    state = SENSOR_STATE_PUBLICAR;
}

static void sensor_state_publicar(void)
{
    ESP_LOGI(TAG, "Temp: %.2f C | pH: %.2f | TDS: %.3f V | Turbidez: %.3f V",
             working.temperatura_c, working.ph, working.tds_ppm, working.turbidez_ntu);
    xQueueOverwrite(sensor_data_queue, &working);
    state = SENSOR_STATE_IDLE;
}

static void sensor_run(void)
{
    switch (state) {
        case SENSOR_STATE_IDLE:
            sensor_state_idle();
            break;
        case SENSOR_STATE_MEDIR:
            sensor_state_medir();
            break;
        case SENSOR_STATE_PROCESAR:
            sensor_state_procesar();
            break;
        case SENSOR_STATE_PUBLICAR:
            sensor_state_publicar();
            break;
    }
}

void task_sensor(void *pvParameters)
{
    sensor_init();

    while (1) {
        sensor_run();
    }
}
