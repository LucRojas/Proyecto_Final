/**
 * @file task_power.c
 * @brief Tarea de administración de la alimentación del equipo.
 *
 * Mide la tensión de la batería (1S Li-ion) en el canal AIN3 del ADS1115, calcula
 * el estado de carga con una escala lineal (3,00 V = 0 %, 4,00 V = 100 %) y publica
 * el estado de la alimentación a power_event_queue.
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
 * conocida en BAT+ (medida con multímetro) y k = V_ref / V_medida, con V_medida el promedio
 * de BAT_CAL_RAFAGAS mediciones en vacío. Registro NVS "bat" (namespace "sensor_cal") con
 * el factor y las tensiones de las que salió. Procedimiento: 04-LinuxEmbebido/calibracion/05_bateria.md.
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

#include <math.h>

/*******************************************
 *      PARÁMETROS DE MEDICIÓN
 ******************************************/
#define BAT_ADC_CHANNEL      3                 /* AIN3 del ADS1115 */
#define BAT_ADC_PGA          ADS1115_PGA_4_096V
#define BAT_ADC_VREF         4.096f
#define BAT_DIVIDER_RATIO    2.0f              /* Divisor resistivo R12-R13 (=AJUSTE_BAT) */
#define BAT_CAL_DEFAULT      1.0f              /* Factor de calibración sin calibrar */
#define BAT_CAL_MIN          0.95f             /* Divisor con resistencias de 1 % */
#define BAT_CAL_MAX          1.05f
#define BAT_CAL_REF_V_MIN    3.0f              /* Tensión de referencia admitida en BAT+ */
#define BAT_CAL_REF_V_MAX    6.0f
#define BAT_CAL_RAFAGAS      3                 /* Mediciones en vacío para la estabilidad */
#define BAT_CAL_ESTAB_BANDA_V 0.003f           /* max − min admitido en AIN3 */
#define BAT_NSAMP            10                /* Muestras de la ráfaga */
#define BAT_TRIM             2                 /* Muestras descartadas en cada extremo */

/* Tiempos (referencia: apagar cargador y esperar >650ms para medir en vacío) */
#define BAT_SETTLE_MS        650
#define BAT_PERIOD_MS        10000             /* Cadencia de medición (cualquier fuente) */
#define BAT_DEBOUNCE_MS      50                /* Antirrebote de VCC_DET */

/* Rango de una celda presente (fuera de esto → sin batería) */
#define BAT_V_MAX_VALID      4.35f
#define BAT_V_MIN_VALID      2.50f

/* Escala del estado de carga: lineal, 0 % en BAT_V_EMPTY y 100 % en BAT_V_FULL */
#define BAT_V_FULL           4.00f
#define BAT_V_EMPTY          3.00f

#define BAT_NVS_NAMESPACE    "sensor_cal"
#define BAT_NVS_KEY          "bat"
#define BAT_NVS_KEY_LEGACY   "bat_k" /* esquema anterior (float suelto): se descarta */

#define POWER_SET_LEN (BINARY_SEM_LEN /* vcc_sem */ + CALIB_QUEUE_LEN /* calib_bat_queue */)

static const char *TAG = "TASK_POWER";

/* Registro NVS: constante (se usa para medir) y mediciones (registro de la calibración). */
typedef struct {
    float factor_k;
    float tension_referencia_v;
    float tension_medida_v;
} cal_bat_t;

static cal_bat_t cal_bat;
static bool cal_bat_calibrado;

static SemaphoreHandle_t vcc_sem;
static QueueSetHandle_t power_set;
static bool ext_power;
static TickType_t last_measure;

/**
 * @brief Convierte una tensión de batería a porcentaje (lineal entre BAT_V_EMPTY y BAT_V_FULL).
 */
static uint8_t bat_percent_from_voltage(float v)
{
    if (v >= BAT_V_FULL) {
        return 100;
    }
    if (v <= BAT_V_EMPTY) {
        return 0;
    }
    float pct = 100.0f * (v - BAT_V_EMPTY) / (BAT_V_FULL - BAT_V_EMPTY);
    return (uint8_t)(pct + 0.5f);
}

static void power_measure(bool plug);
static void power_cal_load(void);
static void power_send_estado(void);

static void power_vcc_isr_cb(void)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(vcc_sem, &woken);
    portYIELD_FROM_ISR(woken);
}

static void power_init(void)
{
    vcc_sem = xSemaphoreCreateBinary();
    power_set = xQueueCreateSet(POWER_SET_LEN);
    xQueueAddToSet(vcc_sem, power_set);
    xQueueAddToSet(calib_bat_queue, power_set);

    if (drv_power_vcc_irq_start(power_vcc_isr_cb) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo instalar la interrupcion de VCC_DET");
    }

    power_cal_load();
    power_send_estado();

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

/*******************************************
 *      CALIBRACIÓN
 ******************************************/

static void power_cal_defaults(void)
{
    cal_bat = (cal_bat_t){ .factor_k = BAT_CAL_DEFAULT, .tension_referencia_v = NAN, .tension_medida_v = NAN };
    cal_bat_calibrado = false;
}

static bool power_cal_valid(const cal_bat_t *c)
{
    return isfinite(c->factor_k) && c->factor_k >= BAT_CAL_MIN && c->factor_k <= BAT_CAL_MAX;
}

/**
 * @brief Carga el registro "bat": sin clave, tamaño distinto o factor fuera de límites -> fábrica.
 */
static void power_cal_load(void)
{
    power_cal_defaults();

    nvs_handle_t h;
    esp_err_t ret = nvs_open(BAT_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo abrir NVS '%s': %s", BAT_NVS_NAMESPACE, esp_err_to_name(ret));
        return;
    }
    if (nvs_erase_key(h, BAT_NVS_KEY_LEGACY) == ESP_OK) {
        nvs_commit(h);
        ESP_LOGW(TAG, "Se descarto la calibracion del esquema anterior ('%s')", BAT_NVS_KEY_LEGACY);
    }

    cal_bat_t stored;
    size_t len = sizeof(stored);
    ret = nvs_get_blob(h, BAT_NVS_KEY, &stored, &len);
    nvs_close(h);

    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Bateria sin calibrar, factor=%.3f", cal_bat.factor_k);
    } else if (ret != ESP_OK || len != sizeof(stored)) {
        ESP_LOGE(TAG, "Calibracion de bateria: registro invalido (%s, %u bytes), valores de fabrica",
                 esp_err_to_name(ret), (unsigned)len);
    } else if (!power_cal_valid(&stored)) {
        ESP_LOGE(TAG, "Calibracion de bateria: factor %.4f fuera de [%.2f, %.2f], valores de fabrica",
                 stored.factor_k, BAT_CAL_MIN, BAT_CAL_MAX);
    } else {
        cal_bat = stored;
        cal_bat_calibrado = true;
    }
}

/**
 * @brief Escribe (rec != NULL) o borra (rec == NULL) el registro "bat".
 */
static esp_err_t power_cal_nvs(const cal_bat_t *rec)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(BAT_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    if (rec != NULL) {
        ret = nvs_set_blob(h, BAT_NVS_KEY, rec, sizeof(*rec));
    } else {
        ret = nvs_erase_key(h, BAT_NVS_KEY);
        if (ret == ESP_ERR_NVS_NOT_FOUND) {
            ret = ESP_OK;
        }
    }
    if (ret == ESP_OK) {
        ret = nvs_commit(h);
    }
    nvs_close(h);
    return ret;
}

static void power_send_estado(void)
{
    calib_estado_bat_t e = { .calibrado = cal_bat_calibrado, .factor_k = cal_bat.factor_k };
    xQueueOverwrite(calib_estado_bat_queue, &e);
}

/**
 * @brief Mide BAT_CAL_RAFAGAS veces en vacío y exige que no varíen más que la banda.
 * @param[out] v_bat Tensión en BAT+ sin factor de calibración (promedio).
 */
static calib_err_t power_cal_measure(float *v_bat)
{
    float sum = 0.0f, min = 0.0f, max = 0.0f;
    for (int i = 0; i < BAT_CAL_RAFAGAS; i++) {
        float v_ain = 0.0f;
        if (power_read_vain(&v_ain) != ESP_OK || v_ain <= 0.0f) {
            return CALIB_ERR_LECTURA;
        }
        if (i == 0 || v_ain < min) min = v_ain;
        if (i == 0 || v_ain > max) max = v_ain;
        sum += v_ain;
    }
    *v_bat = (sum / BAT_CAL_RAFAGAS) * BAT_DIVIDER_RATIO;
    if (max - min > BAT_CAL_ESTAB_BANDA_V) {
        ESP_LOGW(TAG, "Calibracion bateria inestable: %.4f V en AIN3 (bateria conectada o fuente con ripple?)",
                 max - min);
        return CALIB_ERR_INESTABLE;
    }
    return CALIB_ERR_NONE;
}

static calib_err_t power_cal_point(float v_ref, calib_ack_t *ack)
{
    if (v_ref < BAT_CAL_REF_V_MIN || v_ref > BAT_CAL_REF_V_MAX) {
        return CALIB_ERR_REF_RANGO;
    }
    float v_bat = 0.0f;
    calib_err_t err = power_cal_measure(&v_bat);
    ack->aux[0] = v_bat;
    if (err != CALIB_ERR_NONE) {
        return err;
    }

    cal_bat_t rec = { .factor_k = v_ref / v_bat, .tension_referencia_v = v_ref, .tension_medida_v = v_bat };
    ack->value = rec.factor_k;
    if (!power_cal_valid(&rec)) {
        ESP_LOGW(TAG, "Calibracion bateria rechazada: factor=%.4f fuera de [%.2f, %.2f]",
                 rec.factor_k, BAT_CAL_MIN, BAT_CAL_MAX);
        return CALIB_ERR_RANGO;
    }
    esp_err_t ret = power_cal_nvs(&rec);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al guardar calibracion de bateria: %s", esp_err_to_name(ret));
        return CALIB_ERR_NVS;
    }
    cal_bat = rec;
    cal_bat_calibrado = true;
    return CALIB_ERR_NONE;
}

static calib_err_t power_cal_reset(void)
{
    power_cal_defaults();
    esp_err_t ret = power_cal_nvs(NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al borrar calibracion de bateria: %s", esp_err_to_name(ret));
        return CALIB_ERR_NVS;
    }
    return CALIB_ERR_NONE;
}

/**
 * @brief Un sensor a la vez: no se calibra la batería con una calibración de task_sensor en curso.
 */
static calib_err_t power_cal_bloqueo(void)
{
    EventBits_t bits = xEventGroupGetBits(system_state_event_group);
    if (bits & CALIB_BIT_ESPERA) {
        return CALIB_ERR_OCUPADO;
    }
    if (bits & CALIB_BIT_SESION_TEMP) {
        return CALIB_ERR_SESION_TEMP;
    }
    if (bits & CALIB_BIT_SESION_PH) {
        return CALIB_ERR_SESION_PH;
    }
    return CALIB_ERR_NONE;
}

static void power_calibrate(const calib_cmd_t *cmd)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);

    if (cmd->action == CALIB_ACTION_RESET) {
        ack.err = power_cal_reset();
    } else {
        ack.err = power_cal_bloqueo();
        if (ack.err == CALIB_ERR_NONE) {
            xEventGroupSetBits(system_state_event_group, CALIB_BIT_BAT);
            ack.err = power_cal_point(cmd->ref, &ack);
            xEventGroupClearBits(system_state_event_group, CALIB_BIT_BAT);
        }
    }
    ack.ok = (ack.err == CALIB_ERR_NONE);

    ESP_LOGI(TAG, "Calibracion bateria accion=%d ref=%.3f V -> err=%d factor=%.4f",
             cmd->action, cmd->ref, ack.err, ack.value);
    if (xQueueSend(calib_ack_queue, &ack, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de respuestas de calibracion llena, respuesta descartada");
    }
    if (ack.ok || cmd->action == CALIB_ACTION_RESET) {
        power_send_estado();
    }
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
        evt.battery_voltage = v_ain * BAT_DIVIDER_RATIO * cal_bat.factor_k;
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
    TickType_t period = pdMS_TO_TICKS(BAT_PERIOD_MS);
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
