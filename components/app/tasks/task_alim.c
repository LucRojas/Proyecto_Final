/**
 * @file task_alim.c
 * @brief Tarea de alimentación: batería, fuente externa y calibración del divisor.
 *
 * La batería se mide cada 10 s con el cargador apagado (en vacío): se espera 650 ms a que se
 * descarguen las capacidades y se toma una media recortada. El % es lineal entre 3,00 V y
 * 4,00 V. Para que no oscile, la tensión pasa por un pasabajos de primer orden y el % por un
 * trinquete: a batería sólo baja y con fuente externa sólo sube. VCC_DET se atiende por interrupción, que también despierta del light-sleep.
 * El pin CHRG del TP4056 no está cableado: alim_externa indica fuente, no carga.
 *
 * Calibración, sin batería: VCC/2 puenteado en AIN3, V_ref = 2 * V_AIN3 medida y k = V_ref / V_medida.
 * Procedimiento: 04-LinuxEmbebido/calibracion/05_bateria.md.
 *
 * @author Luciano Rojas
 * @date 2026-07
 */

#include "task_alim.h"
#include "app_ipc.h"
#include "msg_alim.h"
#include "msg_calib.h"
#include "hardware.h"
#include "sensor_filtro.h"
#include "cal_nvs.h"
#include "task_sistema.h"
#include "drv_ads1115.h"
#include "drv_power.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_log.h"

#include <math.h>
#include <stdlib.h>

#define ALIM_ADC_PGA  ADS1115_PGA_4_096V
#define ALIM_ADC_VREF 4.096f

#define BAT_MUESTRAS        10
#define BAT_RECORTE         2
#define BAT_ASENTAMIENTO_MS 650 /* cargador apagado hasta que la tensión en vacío se estabiliza */
#define BAT_PERIODO_MS      10000
#define ALIM_ANTIRREBOTE_MS 50

/* Fuera de este rango no hay una celda conectada. */
#define BAT_V_MAX_PRESENTE 4.35f
#define BAT_V_MIN_PRESENTE 2.50f

#define BAT_TAU_S 60.0f

/* Trinquete: una diferencia contra el sentido permitido que dura BAT_RESYNC_LECTURAS
 * mediciones seguidas es real (lectura inicial con un transitorio, cambio de celda). */
#define BAT_RESYNC_PCT      10
#define BAT_RESYNC_LECTURAS 3

#define BAT_V_LLENA 4.00f
#define BAT_V_VACIA 3.00f

#define BAT_CAL_FABRICA       1.0f
#define BAT_CAL_MIN           0.95f /* divisor con resistencias de 1 % */
#define BAT_CAL_MAX           1.05f
#define BAT_CAL_REF_V_MIN     3.0f
#define BAT_CAL_REF_V_MAX     6.0f
#define BAT_CAL_RAFAGAS       10     /* ~6,5 s: promedia la oscilación del TP4056 sin batería */
#define BAT_CAL_ESTAB_BANDA_V 0.030f /* max - min entre ráfagas, en AIN3: puente suelto o mal contacto */
#define BAT_NVS_CLAVE         "bat"

#define ALIM_SET_LEN (BINARY_SEM_LEN /* s_sem_vcc */ + CALIB_QUEUE_LEN /* g_queue_calib_bat */)

static const char *TAG = "TASK_ALIM";

/* Registro NVS: la constante y las tensiones de las que salió. */
typedef struct {
    float factor_k;
    float tension_referencia_v;
    float tension_medida_v;
} cal_bat_t;

static cal_bat_t s_cal_bat;

static SemaphoreHandle_t s_sem_vcc;
static QueueSetHandle_t s_set;
static bool s_alim_externa;
static TickType_t s_ultima_medicion;

static sensor_filtro_pasabajos_t s_filtro_bat;
static uint8_t s_pct;
static bool s_pct_iniciado;
static uint8_t s_resync_cuenta;

static uint8_t bat_porcentaje(float v)
{
    if (v >= BAT_V_LLENA) {
        return 100;
    }
    if (v <= BAT_V_VACIA) {
        return 0;
    }
    float pct = 100.0f * (v - BAT_V_VACIA) / (BAT_V_LLENA - BAT_V_VACIA);
    return (uint8_t)(pct + 0.5f);
}

/* Con fuente externa sólo sube, a batería sólo baja. */
static uint8_t bat_trinquete(uint8_t pct, bool fuente_externa)
{
    if (!s_pct_iniciado) {
        s_pct = pct;
        s_pct_iniciado = true;
        s_resync_cuenta = 0;
    } else if (fuente_externa ? pct > s_pct : pct < s_pct) {
        s_pct = pct;
        s_resync_cuenta = 0;
    } else if (abs((int)pct - (int)s_pct) >= BAT_RESYNC_PCT) {
        if (++s_resync_cuenta >= BAT_RESYNC_LECTURAS) {
            ESP_LOGW(TAG, "Bateria: resincronizacion %u%% -> %u%%", s_pct, pct);
            s_pct = pct;
            s_resync_cuenta = 0;
        }
    } else {
        s_resync_cuenta = 0;
    }
    return s_pct;
}

static void bat_reiniciar_filtros(void)
{
    sensor_filtro_pasabajos_reiniciar(&s_filtro_bat);
    s_pct_iniciado = false;
}

static void alim_medir(bool fuente_externa);
static cal_nvs_registro_t s_cal_bat_reg;
static void alim_enviar_estado(void);

static void alim_vcc_isr_cb(void)
{
    BaseType_t despertada = pdFALSE;
    xSemaphoreGiveFromISR(s_sem_vcc, &despertada);
    portYIELD_FROM_ISR(despertada);
}

static void alim_iniciar(void)
{
    s_sem_vcc = xSemaphoreCreateBinary();
    s_set = xQueueCreateSet(ALIM_SET_LEN);
    xQueueAddToSet(s_sem_vcc, s_set);
    xQueueAddToSet(g_queue_calib_bat, s_set);

    if (drv_power_vcc_irq_start(alim_vcc_isr_cb) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo instalar la interrupcion de VCC_DET");
    }

    s_filtro_bat.alfa = 1.0f - expf(-(BAT_PERIODO_MS / 1000.0f) / BAT_TAU_S);

    cal_nvs_cargar(&s_cal_bat_reg, 1);
    alim_enviar_estado();

    s_alim_externa = drv_power_vcc_present();
    alim_medir(s_alim_externa);
    s_ultima_medicion = xTaskGetTickCount();

    /* El ciclo más largo (BAT_PERIODO_MS + una calibración) queda lejos de
     * CONFIG_ESP_TASK_WDT_TIMEOUT_S. */
    if (esp_task_wdt_add(NULL) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo registrar la tarea en el watchdog");
    }
}

/* Media recortada de BAT_MUESTRAS lecturas de AIN3, sin divisor ni calibración. */
static esp_err_t alim_muestrear_vain(float *v_ain)
{
    float muestras[BAT_MUESTRAS];
    esp_err_t ret = ESP_OK;
    for (int i = 0; i < BAT_MUESTRAS && ret == ESP_OK; i++) {
        int16_t raw = 0;
        ret = drv_ads1115_read_channel(HW_ADC_CH_BATTERY, ALIM_ADC_PGA, ALIM_ADC_VREF, &raw, &muestras[i]);
    }
    if (ret == ESP_OK) {
        *v_ain = sensor_filtro_media_recortada(muestras, BAT_MUESTRAS, BAT_RECORTE);
    }
    return ret;
}

/* Tensión en AIN3 en vacío: cargador apagado durante la medición. */
static esp_err_t alim_leer_vain(float *v_ain)
{
    drv_power_charger_enable(false);
    vTaskDelay(pdMS_TO_TICKS(BAT_ASENTAMIENTO_MS));
    esp_err_t ret = alim_muestrear_vain(v_ain);
    /* Se vuelve a leer VCC_DET: la fuente pudo cambiar durante la medición. */
    drv_power_charger_enable(drv_power_vcc_present());
    return ret;
}

/* --- Calibración --- */

static void alim_cal_fabrica(void *reg)
{
    *(cal_bat_t *)reg =
        (cal_bat_t){ .factor_k = BAT_CAL_FABRICA, .tension_referencia_v = NAN, .tension_medida_v = NAN };
}

static bool alim_cal_valida(const void *reg)
{
    const cal_bat_t *c = reg;
    return isfinite(c->factor_k) && c->factor_k >= BAT_CAL_MIN && c->factor_k <= BAT_CAL_MAX;
}

static cal_nvs_registro_t s_cal_bat_reg = {
    BAT_NVS_CLAVE, &s_cal_bat, sizeof(s_cal_bat), false, alim_cal_fabrica, alim_cal_valida,
};

static void alim_enviar_estado(void)
{
    calib_estado_bat_t e = { .calibrado = s_cal_bat_reg.calibrado, .factor_k = s_cal_bat.factor_k };
    xQueueOverwrite(g_queue_calib_estado_bat, &e);
}

/* Promedio de BAT_CAL_RAFAGAS ráfagas separadas BAT_ASENTAMIENTO_MS, como el promedio que muestra
 * el multímetro. Sin batería, BAT+ lo maneja el TP4056 (oscila) y arrastra el nodo AIN3 por el
 * divisor: el cargador no se toca, así el ADC mide el mismo estado que el multímetro. */
static calib_error_t alim_cal_medir(float *v_bat)
{
    float suma = 0.0f, min = 0.0f, max = 0.0f;
    for (int i = 0; i < BAT_CAL_RAFAGAS; i++) {
        float v_ain = 0.0f;
        vTaskDelay(pdMS_TO_TICKS(BAT_ASENTAMIENTO_MS));
        if (alim_muestrear_vain(&v_ain) != ESP_OK || v_ain <= 0.0f) {
            return CALIB_ERR_LECTURA;
        }
        if (i == 0 || v_ain < min) {
            min = v_ain;
        }
        if (i == 0 || v_ain > max) {
            max = v_ain;
        }
        suma += v_ain;
    }
    *v_bat = (suma / BAT_CAL_RAFAGAS) * HW_DIVIDER_BATTERY;
    ESP_LOGI(TAG, "Calibracion bateria: AIN3 media %.4f V, max - min %.4f V en %d rafagas",
             suma / BAT_CAL_RAFAGAS, max - min, BAT_CAL_RAFAGAS);
    if (max - min > BAT_CAL_ESTAB_BANDA_V) {
        ESP_LOGW(TAG, "Calibracion bateria inestable: %.4f V en AIN3 (puente suelto o mal contacto?)",
                 max - min);
        return CALIB_ERR_INESTABLE;
    }
    return CALIB_ERR_NINGUNO;
}

static calib_error_t alim_cal_punto(float v_ref, calib_ack_t *ack)
{
    if (v_ref < BAT_CAL_REF_V_MIN || v_ref > BAT_CAL_REF_V_MAX) {
        return CALIB_ERR_REF_RANGO;
    }
    float v_bat = 0.0f;
    calib_error_t err = alim_cal_medir(&v_bat);
    ack->aux[0] = v_bat;
    if (err != CALIB_ERR_NINGUNO) {
        return err;
    }

    cal_bat_t reg = { .factor_k = v_ref / v_bat, .tension_referencia_v = v_ref, .tension_medida_v = v_bat };
    ack->valor = reg.factor_k;
    if (!alim_cal_valida(&reg)) {
        ESP_LOGW(TAG, "Calibracion bateria rechazada: factor=%.4f fuera de [%.2f, %.2f]", reg.factor_k,
                 BAT_CAL_MIN, BAT_CAL_MAX);
        return CALIB_ERR_RANGO;
    }
    return (cal_nvs_guardar(&s_cal_bat_reg, &reg) == ESP_OK) ? CALIB_ERR_NINGUNO : CALIB_ERR_NVS;
}

static calib_error_t alim_cal_restaurar(void)
{
    return (cal_nvs_borrar(&s_cal_bat_reg) == ESP_OK) ? CALIB_ERR_NINGUNO : CALIB_ERR_NVS;
}

/* Un sensor a la vez: no se calibra la batería si task_sensor tiene una calibración en curso. */
static calib_error_t alim_cal_bloqueo(void)
{
    EventBits_t bits = xEventGroupGetBits(g_event_group_sistema);
    if (bits & CALIB_BIT_ESPERA) {
        return CALIB_ERR_OCUPADO;
    }
    if (bits & CALIB_BIT_SESION_TEMP) {
        return CALIB_ERR_SESION_TEMP;
    }
    if (bits & CALIB_BIT_SESION_PH) {
        return CALIB_ERR_SESION_PH;
    }
    return CALIB_ERR_NINGUNO;
}

static void alim_calibrar(const calib_comando_t *cmd)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);

    if (cmd->accion == CALIB_ACCION_RESTAURAR) {
        ack.err = alim_cal_restaurar();
    } else {
        ack.err = alim_cal_bloqueo();
        if (ack.err == CALIB_ERR_NINGUNO) {
            xEventGroupSetBits(g_event_group_sistema, CALIB_BIT_BAT);
            ack.err = alim_cal_punto(cmd->ref, &ack);
            xEventGroupClearBits(g_event_group_sistema, CALIB_BIT_BAT);
        }
    }
    ack.ok = (ack.err == CALIB_ERR_NINGUNO);

    ESP_LOGI(TAG, "Calibracion bateria accion=%d ref=%.3f V -> err=%d factor=%.4f", cmd->accion, cmd->ref,
             ack.err, ack.valor);
    if (xQueueSend(g_queue_calib_ack, &ack, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de respuestas de calibracion llena, respuesta descartada");
    }
    if (ack.ok || cmd->accion == CALIB_ACCION_RESTAURAR) {
        alim_enviar_estado();
    }
}

static void alim_medir(bool fuente_externa)
{
    float v_ain = 0.0f;
    bool ok = alim_leer_vain(&v_ain) == ESP_OK;
    sistema_estado_hw(SALUD_BIT_FALLA_ADC, drv_ads1115_consecutive_failures() >= SALUD_FALLAS_UMBRAL);

    msg_alim_t evt = { 0 };
    evt.t_us = esp_timer_get_time();
    evt.valida = ok;
    float v_bat = ok ? v_ain * HW_DIVIDER_BATTERY * s_cal_bat.factor_k : 0.0f;
    /* La presencia se decide con la lectura sin filtrar: sacar la celda se ve en el momento. */
    evt.bat_presente = ok && (v_bat >= BAT_V_MIN_PRESENTE) && (v_bat <= BAT_V_MAX_PRESENTE);
    if (evt.bat_presente) {
        evt.tension_bat_v = sensor_filtro_pasabajos_actualizar(&s_filtro_bat, v_bat);
        evt.porcentaje_bat = bat_trinquete(bat_porcentaje(evt.tension_bat_v), fuente_externa);
    } else {
        evt.tension_bat_v = v_bat;
        /* Una falla del ADC no reinicia: la próxima lectura válida sigue desde donde estaba. */
        if (ok) {
            bat_reiniciar_filtros();
        }
    }
    evt.alim_externa = fuente_externa;

    ESP_LOGI(TAG, "Bateria: %.3f V (%.3f V filtrada) | %u%% | charging=%d | present=%d | valid=%d", v_bat,
             evt.tension_bat_v, evt.porcentaje_bat, evt.alim_externa, evt.bat_presente, evt.valida);

    xQueueOverwrite(g_queue_alim_sistema, &evt);
    if (g_queue_alim_mqtt != NULL) {
        xQueueOverwrite(g_queue_alim_mqtt, &evt);
    }
    if (g_queue_alim_display != NULL) {
        xQueueOverwrite(g_queue_alim_display, &evt);
    }
}

/* Devuelve true si la fuente cambió. */
static bool alim_atender_vcc(bool fuente_anterior, bool *fuente_salida)
{
    xSemaphoreTake(s_sem_vcc, 0);
    drv_power_vcc_irq_disarm();
    vTaskDelay(pdMS_TO_TICKS(ALIM_ANTIRREBOTE_MS));

    bool fuente_externa = drv_power_vcc_present();
    drv_power_charger_enable(fuente_externa);
    drv_power_vcc_irq_arm(fuente_externa);

    *fuente_salida = fuente_externa;
    if (fuente_externa != fuente_anterior) {
        ESP_LOGI(TAG, "VCC_DET -> %s", fuente_externa ? "alimentacion externa" : "bateria");
    }
    return fuente_externa != fuente_anterior;
}

static void alim_ejecutar(void)
{
    esp_task_wdt_reset();

    TickType_t periodo = pdMS_TO_TICKS(BAT_PERIODO_MS);
    TickType_t transcurrido = xTaskGetTickCount() - s_ultima_medicion;
    TickType_t espera = transcurrido < periodo ? periodo - transcurrido : 0;

    QueueSetMemberHandle_t miembro = xQueueSelectFromSet(s_set, espera);

    bool medir = (miembro == NULL);
    if (miembro == s_sem_vcc) {
        medir = alim_atender_vcc(s_alim_externa, &s_alim_externa);
    } else if (miembro == g_queue_calib_bat) {
        calib_comando_t cmd;
        if (xQueueReceive(g_queue_calib_bat, &cmd, 0) == pdTRUE) {
            alim_calibrar(&cmd);
        }
    }

    if (medir) {
        alim_medir(s_alim_externa);
        s_ultima_medicion = xTaskGetTickCount();
    }
}

void task_alim(void *pvParameters)
{
    alim_iniciar();

    while (1) {
        alim_ejecutar();
    }
}
