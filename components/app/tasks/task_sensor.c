/**
 * @file task_sensor.c
 * @brief Tarea de adquisición y publicación de mediciones de sensores.
 */

#include "task_sensor.h"
#include "app_shared.h"
#include "drv_ads1115.h"
#include "drv_ds18b20.h"
#include "esp_log.h"

#define TASK_SENSOR_PERIOD_MS 2000

#define SENSOR_CHANNEL_TURBIDEZ 0
#define SENSOR_CHANNEL_TDS      1
#define SENSOR_CHANNEL_PH       2

#define PH4_VOLTAGE 3.00f /* Voltaje medido en pH 4.0 */
#define PH7_VOLTAGE 2.50f /* Voltaje medido en pH 7.0 */

#define SENSOR_DS18B20_GPIO       GPIO_NUM_4
#define SENSOR_DS18B20_RESOLUTION 12

static const char *TAG = "TASK_SENSOR";

typedef enum {
    SENSOR_STATE_IDLE = 0,
    SENSOR_STATE_MEDIR,
    SENSOR_STATE_PROCESAR,
    SENSOR_STATE_PUBLICAR,
} sensor_state_t;

static sensor_state_t state;
static sensor_data_t working;
static drv_ds18b20_handle_t ds18b20_handle;

static void sensor_init(void)
{
    state = SENSOR_STATE_IDLE;

    esp_err_t ret = drv_ads1115_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar ADS1115: %s", esp_err_to_name(ret));
    }

    drv_ds18b20_config_t config = {
        .gpio_pin = SENSOR_DS18B20_GPIO,
        .resolution = SENSOR_DS18B20_RESOLUTION,
    };
    ret = drv_ds18b20_init(&config, &ds18b20_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar DS18B20: %s", esp_err_to_name(ret));
        ds18b20_handle = NULL;
    }
}

/**
 * @brief Devuelve el vref (rango de referencia) correspondiente a un PGA.
 */
static float sensor_pga_vref(uint16_t pga)
{
    switch (pga) {
        case ADS1115_PGA_6_144V: return 6.144f;
        case ADS1115_PGA_4_096V: return 4.096f;
        case ADS1115_PGA_2_048V: return 2.048f;
        case ADS1115_PGA_1_024V: return 1.024f;
        case ADS1115_PGA_0_512V: return 0.512f;
        case ADS1115_PGA_0_256V: return 0.256f;
        default:                 return 4.096f;
    }
}

static esp_err_t sensor_read_channel(uint8_t channel, uint16_t pga, float *voltage)
{
    int16_t adc_raw = 0;

    return drv_ads1115_read_channel(channel, pga, sensor_pga_vref(pga), &adc_raw, voltage);
}

static float sensor_ph_from_voltage(float voltaje)
{
    float slope = (7.0f - 4.0f) / (PH7_VOLTAGE - PH4_VOLTAGE);
    float ph = 7.0f + slope * (voltaje - PH7_VOLTAGE);

    if (ph < 0.0f) ph = 0.0f;
    if (ph > 14.0f) ph = 14.0f;
    return ph;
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
    float ph_voltage = 0.0f;

    if (ds18b20_handle == NULL ||
        drv_ds18b20_read_temperature(ds18b20_handle, &working.temperatura_c) != ESP_OK) {
        ok = false;
    }
    if (sensor_read_channel(SENSOR_CHANNEL_PH, ADS1115_PGA_4_096V, &ph_voltage) == ESP_OK) {
        working.ph = sensor_ph_from_voltage(ph_voltage);
    } else {
        ok = false;
    }
    if (sensor_read_channel(SENSOR_CHANNEL_TDS, ADS1115_PGA_2_048V, &working.tds_ppm) != ESP_OK) {
        ok = false;
    }
    if (sensor_read_channel(SENSOR_CHANNEL_TURBIDEZ, ADS1115_PGA_2_048V, &working.turbidez_ntu) != ESP_OK) {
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
    if (sensor_data_mqtt_queue != NULL) {
        xQueueOverwrite(sensor_data_mqtt_queue, &working);
    }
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
