/**
 * @file task_sensor.c
 * @brief Tarea de adquisición, acondicionamiento y publicación de mediciones de sensores.
 *
 * Por canal analógico: ráfaga de muestras -> media recortada -> pasabajos de primer orden
 * (en tensión) -> conversión a unidad física con compensación por temperatura (sensor_conv).
 * La calibración (sensor_cal) se alimenta con la lectura filtrada de cada ciclo.
 *
 * Mide cada 2 s con cualquier fuente: el consumo lo dominan los periféricos, no la
 * cadencia de medición.
 */

#include "task_sensor.h"
#include "app_ipc.h"
#include "msg_sensor.h"
#include "hardware.h"
#include "sensor_filtro.h"
#include "sensor_conv.h"
#include "sensor_cal.h"
#include "task_sistema.h"
#include "drv_ads1115.h"
#include "drv_ds18b20.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"

#include <math.h>

#define SENSOR_PERIODO_MS 2000

#define SENSOR_ADC_PGA  ADS1115_PGA_4_096V
#define SENSOR_ADC_VREF 4.096f

#define SENSOR_MUESTRAS 10
#define SENSOR_RECORTE  2

/* Pasabajos de primer orden: alpha = 1 - exp(-T/tau), con T = SENSOR_PERIODO_MS */
#define SENSOR_TAU_PH_S   10.7f
#define SENSOR_TAU_TDS_S  10.7f
#define SENSOR_TAU_TURB_S 7.0f

#define SENSOR_DS18B20_RESOLUCION 12

static const char *TAG = "TASK_SENSOR";

typedef enum {
    SENSOR_ESPERAR = 0,
    SENSOR_MEDIR,
    SENSOR_PROCESAR,
    SENSOR_PUBLICAR,
} sensor_estado_t;

/**
 * @brief Canal analógico: tensión cruda del ciclo y su salida filtrada.
 */
typedef struct {
    uint8_t canal;
    float v_cruda;
    bool ok;
    sensor_filtro_pasabajos_t filtro;
} sensor_canal_t;

static sensor_estado_t s_estado;
static msg_sensor_t s_medicion;
static drv_ds18b20_handle_t s_ds18b20;
static uint8_t s_ds18b20_fallas; /* lecturas fallidas seguidas */
static TickType_t s_ultimo_despertar;

static sensor_canal_t s_canal_ph   = { .canal = HW_ADC_CH_PH };
static sensor_canal_t s_canal_tds  = { .canal = HW_ADC_CH_TDS };
static sensor_canal_t s_canal_turb = { .canal = HW_ADC_CH_TURBIDITY };

/**
 * @brief Tensión en la salida del módulo de turbidez a partir de la del ADC (divisor de la placa).
 */
static float sensor_turb_v_modulo(float v_ain)
{
    return v_ain * HW_DIVIDER_TURBIDITY;
}

/*******************************************
 *      ADQUISICIÓN
 ******************************************/

static void sensor_adquirir_canal(sensor_canal_t *canal)
{
    float muestras[SENSOR_MUESTRAS];

    canal->ok = true;
    for (int i = 0; i < SENSOR_MUESTRAS; i++) {
        int16_t crudo = 0;
        if (drv_ads1115_read_channel(canal->canal, SENSOR_ADC_PGA, SENSOR_ADC_VREF,
                                     &crudo, &muestras[i]) != ESP_OK) {
            canal->ok = false;
            return;
        }
    }
    canal->v_cruda = sensor_filtro_media_recortada(muestras, SENSOR_MUESTRAS, SENSOR_RECORTE);
}

static float sensor_alfa_pasabajos(float tau_s)
{
    return 1.0f - expf(-(SENSOR_PERIODO_MS / 1000.0f) / tau_s);
}

static void sensor_iniciar(void)
{
    s_estado = SENSOR_ESPERAR;

    drv_ds18b20_config_t config = {
        .gpio_pin = HW_GPIO_DS18B20,
        .resolution = SENSOR_DS18B20_RESOLUCION,
    };
    esp_err_t ret = drv_ds18b20_init(&config, &s_ds18b20);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error al inicializar DS18B20: %s", esp_err_to_name(ret));
        s_ds18b20 = NULL;
    }

    sensor_cal_iniciar();
    ESP_LOGW(TAG, "pH y TDS en el mismo recipiente interfieren (lazo de masa sin aislacion)");

    s_canal_ph.filtro.alfa = sensor_alfa_pasabajos(SENSOR_TAU_PH_S);
    s_canal_tds.filtro.alfa = sensor_alfa_pasabajos(SENSOR_TAU_TDS_S);
    s_canal_turb.filtro.alfa = sensor_alfa_pasabajos(SENSOR_TAU_TURB_S);
    s_ultimo_despertar = xTaskGetTickCount();

    /* Watchdog: si un ciclo no termina en CONFIG_ESP_TASK_WDT_TIMEOUT_S (p. ej. bus I2C
     * trabado) el equipo se reinicia. */
    if (esp_task_wdt_add(NULL) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo registrar la tarea en el watchdog");
    }
}

static void sensor_estado_esperar(void)
{
    esp_task_wdt_reset();
    vTaskDelayUntil(&s_ultimo_despertar, pdMS_TO_TICKS(SENSOR_PERIODO_MS));
    s_estado = SENSOR_MEDIR;
}

static void sensor_estado_medir(void)
{
    s_medicion.t_us = esp_timer_get_time();
    s_medicion.valida_temp = (s_ds18b20 != NULL) &&
        (drv_ds18b20_read_temperature(s_ds18b20, &s_medicion.temp_cruda_c) == ESP_OK);
    if (s_medicion.valida_temp) {
        const cal_temp_t *cal = sensor_cal_temp();
        s_medicion.temperatura_c = sensor_conv_temperatura(s_medicion.temp_cruda_c, cal->ganancia, cal->offset_c);
    }

    sensor_adquirir_canal(&s_canal_ph);
    sensor_adquirir_canal(&s_canal_tds);
    sensor_adquirir_canal(&s_canal_turb);

    s_ds18b20_fallas = s_medicion.valida_temp ? 0 : (s_ds18b20_fallas < UINT8_MAX ? s_ds18b20_fallas + 1 : s_ds18b20_fallas);
    sistema_estado_hw(SALUD_BIT_FALLA_DS18B20, s_ds18b20_fallas >= SALUD_FALLAS_UMBRAL);
    sistema_estado_hw(SALUD_BIT_FALLA_ADC, drv_ads1115_consecutive_failures() >= SALUD_FALLAS_UMBRAL);

    s_estado = SENSOR_PROCESAR;
}

static void sensor_filtrar_canal(sensor_canal_t *canal)
{
    if (canal->ok) {
        sensor_filtro_pasabajos_actualizar(&canal->filtro, canal->v_cruda);
    } else {
        sensor_filtro_pasabajos_reiniciar(&canal->filtro);
    }
}

static void sensor_estado_procesar(void)
{
    sensor_filtrar_canal(&s_canal_ph);
    sensor_filtrar_canal(&s_canal_tds);
    sensor_filtrar_canal(&s_canal_turb);

    float temp_comp_c = s_medicion.valida_temp ? s_medicion.temperatura_c : SENSOR_TEMP_REF_C;

    sensor_cal_lectura_t lectura = {
        .temp_ok = s_medicion.valida_temp, .temp_cruda_c = s_medicion.temp_cruda_c, .temp_c = s_medicion.temperatura_c,
        .ph_ok = s_canal_ph.ok, .v_ph = s_canal_ph.filtro.y,
        .tds_ok = s_canal_tds.ok, .v_tds = s_canal_tds.filtro.y,
        .turb_ok = s_canal_turb.ok, .v_turb = sensor_turb_v_modulo(s_canal_turb.filtro.y),
    };
    sensor_cal_ciclo(&lectura);

    s_medicion.valida_ph = s_canal_ph.ok;
    s_medicion.valida_tds = s_canal_tds.ok;
    s_medicion.valida_ntu = s_canal_turb.ok;
    s_medicion.v_ph = s_canal_ph.filtro.y;
    s_medicion.v_tds = s_canal_tds.filtro.y;
    s_medicion.v_turb = sensor_turb_v_modulo(s_canal_turb.filtro.y);
    s_medicion.tds_saturado = s_canal_tds.ok && (s_canal_tds.filtro.y > TDS_V_SATURACION);
    if (s_canal_ph.ok) {
        const cal_ph_t *cal = sensor_cal_ph();
        s_medicion.ph = sensor_conv_ph(s_canal_ph.filtro.y, temp_comp_c, cal->tension_ph7_v,
                                    cal->pendiente_acida_v_ph, cal->pendiente_basica_v_ph);
    }
    if (s_canal_tds.ok) {
        s_medicion.tds_ppm = sensor_conv_tds(s_canal_tds.filtro.y, temp_comp_c, sensor_cal_tds()->constante_k);
    }
    if (s_canal_turb.ok) {
        s_medicion.turbidez_ntu = sensor_conv_ntu(s_medicion.v_turb, sensor_cal_turb()->tension_agua_limpia_v);
    }
    s_medicion.valida = s_medicion.valida_temp && s_medicion.valida_ph && s_medicion.valida_tds && s_medicion.valida_ntu;

    if (!s_medicion.valida) {
        ESP_LOGW(TAG, "Fallo de lectura: temp=%d ph=%d tds=%d ntu=%d",
                 s_medicion.valida_temp, s_medicion.valida_ph, s_medicion.valida_tds, s_medicion.valida_ntu);
    }
    s_estado = SENSOR_PUBLICAR;
}

static void sensor_estado_publicar(void)
{
    ESP_LOGI(TAG, "V crudo/filtrado | pH: %.4f/%.4f | TDS: %.4f/%.4f | Turb(AIN): %.4f/%.4f",
             s_canal_ph.v_cruda, s_canal_ph.filtro.y, s_canal_tds.v_cruda, s_canal_tds.filtro.y, s_canal_turb.v_cruda, s_canal_turb.filtro.y);
    ESP_LOGI(TAG, "Temp: %.2f C | pH: %.2f | TDS: %.0f ppm | Turbidez: %.0f NTU",
             s_medicion.temperatura_c, s_medicion.ph, s_medicion.tds_ppm, s_medicion.turbidez_ntu);

    xQueueOverwrite(g_queue_sensor_display, &s_medicion);
    if (g_queue_sensor_mqtt != NULL) {
        xQueueOverwrite(g_queue_sensor_mqtt, &s_medicion);
    }
    s_estado = SENSOR_ESPERAR;
}

static void sensor_ejecutar(void)
{
    switch (s_estado) {
        case SENSOR_ESPERAR:
            sensor_estado_esperar();
            break;
        case SENSOR_MEDIR:
            sensor_estado_medir();
            break;
        case SENSOR_PROCESAR:
            sensor_estado_procesar();
            break;
        case SENSOR_PUBLICAR:
            sensor_estado_publicar();
            break;
    }
}

void task_sensor(void *pvParameters)
{
    sensor_iniciar();

    while (1) {
        sensor_ejecutar();
    }
}
