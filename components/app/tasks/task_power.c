/**
 * @file task_power.c
 * @brief Tarea de administración de la alimentación del equipo.
 *
 * Mide la tensión de la batería (1S Li-ion) en el canal AIN3 del ADS1115, calcula
 * el estado de carga mediante una tabla SoC y publica el estado de la alimentación
 * a power_event_queue.
 *
 * Para obtener una lectura fiable se deshabilita el cargador, se espera a que se
 * descarguen las capacidades y se toma una media recortada de varias muestras en
 * vacío antes de reactivarlo (solo si hay alimentación externa).
 *
 * El cambio de fuente (VCC_DET) se atiende por interrupción, que también despierta
 * al ESP32 del light-sleep: se filtra el rebote, se ajusta CHRG_EN y se publica un
 * evento inmediato, del que task_system deriva el modo de bajo consumo.
 *
 * valid indica que la lectura del ADC fue exitosa; present, que la tensión está en
 * el rango de una celda (sin batería el equipo sigue funcionando con alimentación externa).
 * charging indica presencia de alimentación externa (VCC_DET); el estado CHRG del
 * TP4056 no está cableado.
 *
 * Calibración (comando desde calib_bat_queue): sin batería, se aplica una tensión
 * conocida en BAT+ y factor = V_ref / V_medida. Se persiste en NVS.
 */

#include "task_power.h"
#include "app_shared.h"
#include "sensor_filter.h"
#include "drv_ads1115.h"
#include "drv_power.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "nvs.h"
#include "esp_log.h"

/*******************************************
 *      PARÁMETROS DE MEDICIÓN
 ******************************************/
#define BAT_ADC_CHANNEL      3                 /* AIN3 del ADS1115 */
#define BAT_ADC_PGA          ADS1115_PGA_4_096V
#define BAT_ADC_VREF         4.096f
#define BAT_DIVIDER_RATIO    2.0f              /* Divisor resistivo R12-R13 (=AJUSTE_BAT) */
#define BAT_CAL_DEFAULT      1.0f              /* Factor de calibración sin calibrar */
#define BAT_CAL_MIN          0.9f
#define BAT_CAL_MAX          1.1f
#define BAT_NSAMP            10                /* Muestras de la ráfaga */
#define BAT_TRIM             2                 /* Muestras descartadas en cada extremo */

/* Tiempos (referencia: apagar cargador y esperar >650ms para medir en vacío) */
#define BAT_SETTLE_MS        650
#define BAT_PERIOD_PLUG_MS   10000             /* Cadencia con alimentación externa */
#define BAT_PERIOD_NOPLUG_MS 60000             /* Cadencia a batería */
#define BAT_DEBOUNCE_MS      50                /* Antirrebote de VCC_DET */

/* Rango de una celda presente (fuera de esto → sin batería) */
#define BAT_V_MAX_VALID      4.35f
#define BAT_V_MIN_VALID      2.50f

#define BAT_NVS_NAMESPACE    "sensor_cal"
#define BAT_NVS_KEY          "bat_k"

static const char *TAG = "TASK_POWER";

static float bat_cal_factor = BAT_CAL_DEFAULT;

static SemaphoreHandle_t vcc_sem;
static QueueSetHandle_t power_set;
static bool ext_power;
static TickType_t last_measure;

/**
 * @brief Punto de la tabla de estado de carga: tensión de reposo → porcentaje.
 */
typedef struct {
    float v;
    uint8_t pct;
} bat_soc_point_t;

/* Tabla SoC típica de una celda Li-ion 1S en reposo (orden descendente). */
static const bat_soc_point_t soc_table[] = {
    {4.20f, 100}, {4.10f, 90}, {4.00f, 80}, {3.92f, 70}, {3.86f, 60},
    {3.82f,  50}, {3.79f, 40}, {3.77f, 30}, {3.74f, 20}, {3.70f, 15},
    {3.62f,  10}, {3.50f,  5}, {3.20f,  0},
};

#define SOC_TABLE_LEN (sizeof(soc_table) / sizeof(soc_table[0]))

/**
 * @brief Convierte una tensión de batería a porcentaje interpolando en la tabla SoC.
 */
static uint8_t bat_percent_from_voltage(float v)
{
    if (v >= soc_table[0].v) {
        return soc_table[0].pct;
    }
    if (v <= soc_table[SOC_TABLE_LEN - 1].v) {
        return soc_table[SOC_TABLE_LEN - 1].pct;
    }

    for (size_t i = 0; i < SOC_TABLE_LEN - 1; i++) {
        if (v <= soc_table[i].v && v > soc_table[i + 1].v) {
            float dv = soc_table[i].v - soc_table[i + 1].v;
            float dp = (float)soc_table[i].pct - (float)soc_table[i + 1].pct;
            float pct = soc_table[i + 1].pct + dp * (v - soc_table[i + 1].v) / dv;
            return (uint8_t)(pct + 0.5f);
        }
    }
    return 0;
}

static void power_measure(bool plug);

static void power_vcc_isr_cb(void)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(vcc_sem, &woken);
    portYIELD_FROM_ISR(woken);
}

static void power_init(void)
{
    vcc_sem = xSemaphoreCreateBinary();
    power_set = xQueueCreateSet(1 + CALIB_QUEUE_LEN);
    xQueueAddToSet(vcc_sem, power_set);
    xQueueAddToSet(calib_bat_queue, power_set);

    if (drv_power_vcc_irq_start(power_vcc_isr_cb) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo instalar la interrupcion de VCC_DET");
    }

    bool calibrated = false;
    nvs_handle_t h;
    if (nvs_open(BAT_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        float k = 0.0f;
        size_t len = sizeof(k);
        if (nvs_get_blob(h, BAT_NVS_KEY, &k, &len) == ESP_OK && len == sizeof(k)) {
            bat_cal_factor = k;
            calibrated = true;
        }
        nvs_close(h);
    }
    if (!calibrated) {
        ESP_LOGW(TAG, "Bateria sin calibrar, factor=%.3f", bat_cal_factor);
    }

    ext_power = drv_power_vcc_present();
    power_measure(ext_power);
    last_measure = xTaskGetTickCount();
}

/**
 * @brief Lee la tensión en AIN3 en vacío (cargador apagado), sin aplicar divisor ni calibración.
 */
static esp_err_t power_read_vain(float *v_ain)
{
    /* Apagar el cargador y esperar a que se descarguen las capacidades. */
    drv_power_charger_enable(false);
    vTaskDelay(pdMS_TO_TICKS(BAT_SETTLE_MS));

    float samples[BAT_NSAMP];
    esp_err_t ret = ESP_OK;
    for (int i = 0; i < BAT_NSAMP && ret == ESP_OK; i++) {
        int16_t raw = 0;
        ret = drv_ads1115_read_channel(BAT_ADC_CHANNEL, BAT_ADC_PGA, BAT_ADC_VREF,
                                       &raw, &samples[i]);
    }

    /* Restaurar el cargador solo si hay alimentación externa (lectura actual). */
    drv_power_charger_enable(drv_power_vcc_present());

    if (ret == ESP_OK) {
        *v_ain = sensor_filter_trimmed_mean(samples, BAT_NSAMP, BAT_TRIM);
    }
    return ret;
}

static void power_calibrate(const calib_cmd_t *cmd)
{
    calib_ack_t ack = { .cmd = *cmd, .value = 0.0f, .ok = false, .err = CALIB_ERR_NONE };

    if (cmd->action == CALIB_ACTION_RESET) {
        ack.value = BAT_CAL_DEFAULT;
    } else {
        float v_ain = 0.0f;
        if (power_read_vain(&v_ain) != ESP_OK || v_ain <= 0.0f) {
            ack.err = CALIB_ERR_LECTURA;
        } else {
            ack.value = cmd->ref / (v_ain * BAT_DIVIDER_RATIO);
            if (ack.value < BAT_CAL_MIN || ack.value > BAT_CAL_MAX) {
                ESP_LOGW(TAG, "Calibracion bateria rechazada: factor=%.4f fuera de [%.2f, %.2f]",
                         ack.value, BAT_CAL_MIN, BAT_CAL_MAX);
                ack.err = CALIB_ERR_RANGO;
            }
        }
    }

    if (ack.err == CALIB_ERR_NONE) {
        nvs_handle_t h;
        esp_err_t ret = nvs_open(BAT_NVS_NAMESPACE, NVS_READWRITE, &h);
        if (ret == ESP_OK) {
            if (cmd->action == CALIB_ACTION_RESET) {
                ret = nvs_erase_key(h, BAT_NVS_KEY);
                if (ret == ESP_ERR_NVS_NOT_FOUND) {
                    ret = ESP_OK;
                }
            } else {
                ret = nvs_set_blob(h, BAT_NVS_KEY, &ack.value, sizeof(ack.value));
            }
            if (ret == ESP_OK) {
                ret = nvs_commit(h);
            }
            nvs_close(h);
        }
        if (ret == ESP_OK) {
            bat_cal_factor = ack.value;
        } else {
            ESP_LOGE(TAG, "Error al guardar calibracion de bateria: %s", esp_err_to_name(ret));
            ack.err = CALIB_ERR_NVS;
        }
    }

    ack.ok = (ack.err == CALIB_ERR_NONE);
    ESP_LOGI(TAG, "Calibracion bateria accion=%d ref=%.3f V -> err=%d factor=%.4f",
             cmd->action, cmd->ref, ack.err, ack.value);
    xQueueSend(calib_ack_queue, &ack, 0);
}

/**
 * @brief Mide la batería en vacío, calcula el estado y publica el evento.
 * @param plug Presencia de alimentación externa.
 */
static void power_measure(bool plug)
{
    float v_ain = 0.0f;
    bool ok = power_read_vain(&v_ain) == ESP_OK;

    power_event_t evt = {0};
    evt.t_us = esp_timer_get_time();
    evt.valid = ok;
    if (ok) {
        evt.battery_voltage = v_ain * BAT_DIVIDER_RATIO * bat_cal_factor;
    }
    evt.present = ok && (evt.battery_voltage >= BAT_V_MIN_VALID) &&
                  (evt.battery_voltage <= BAT_V_MAX_VALID);
    evt.battery_percent = evt.present ? bat_percent_from_voltage(evt.battery_voltage) : 0;
    evt.charging = plug;

    ESP_LOGI(TAG, "Bateria: %.3f V | %u%% | charging=%d | present=%d | valid=%d",
             evt.battery_voltage, evt.battery_percent, evt.charging, evt.present, evt.valid);

    xQueueOverwrite(power_event_queue, &evt);
    if (power_event_mqtt_queue != NULL) {
        xQueueOverwrite(power_event_mqtt_queue, &evt);
    }
    if (power_event_display_queue != NULL) {
        xQueueOverwrite(power_event_display_queue, &evt);
    }
}

/**
 * @brief Atiende un cambio de VCC_DET: antirrebote, CHRG_EN y rearmado de la interrupción.
 * @return true si la fuente cambió respecto de plug_prev.
 */
static bool power_handle_vcc(bool plug_prev, bool *plug_out)
{
    xSemaphoreTake(vcc_sem, 0);
    drv_power_vcc_irq_disarm();
    vTaskDelay(pdMS_TO_TICKS(BAT_DEBOUNCE_MS));

    bool plug = drv_power_vcc_present();
    drv_power_charger_enable(plug);
    drv_power_vcc_irq_arm(plug);

    *plug_out = plug;
    if (plug != plug_prev) {
        ESP_LOGI(TAG, "VCC_DET -> %s", plug ? "alimentacion externa" : "bateria");
    }
    return plug != plug_prev;
}

static void power_run(void)
{
    TickType_t period = pdMS_TO_TICKS(ext_power ? BAT_PERIOD_PLUG_MS : BAT_PERIOD_NOPLUG_MS);
    TickType_t elapsed = xTaskGetTickCount() - last_measure;
    TickType_t wait = elapsed < period ? period - elapsed : 0;

    QueueSetMemberHandle_t member = xQueueSelectFromSet(power_set, wait);

    bool measure = (member == NULL);
    if (member == vcc_sem) {
        measure = power_handle_vcc(ext_power, &ext_power);
    } else if (member == calib_bat_queue) {
        calib_cmd_t cmd;
        if (xQueueReceive(calib_bat_queue, &cmd, 0) == pdTRUE) {
            power_calibrate(&cmd);
        }
    }

    if (measure) {
        power_measure(ext_power);
        last_measure = xTaskGetTickCount();
    }
}

void task_power(void *pvParameters)
{
    power_init();

    while (1) {
        power_run();
    }
}
