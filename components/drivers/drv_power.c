/**
 * @file drv_power.c
 * @brief Implementación del driver de alimentación.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "drv_power.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "esp_log.h"
#include "sdkconfig.h"

#define POWER_CPU_FREQ_MAX_MHZ CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ
#define POWER_CPU_FREQ_MIN_MHZ CONFIG_XTAL_FREQ

static const char *TAG = "DRV_POWER";

static drv_power_vcc_cb_t s_vcc_cb;

static void power_vcc_isr(void *arg)
{
    (void)arg;
    /* Nivel: se deshabilita para que no se vuelva a disparar mientras el nivel persiste. */
    gpio_intr_disable(DRV_POWER_GPIO_VCC_DET);
    /* Falla segura: ante cualquier cambio de fuente el cargador se apaga de inmediato (a batería
     * CHRG_EN en alto levanta el gate de Q2); la tarea lo rehabilita tras el antirrebote. */
    gpio_set_level(DRV_POWER_GPIO_CHRG_EN, 0);
    if (s_vcc_cb != NULL) {
        s_vcc_cb();
    }
}

esp_err_t drv_power_init(void)
{
    gpio_config_t vcc_cfg = {
        .pin_bit_mask = (1ULL << DRV_POWER_GPIO_VCC_DET),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&vcc_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    bool present = drv_power_vcc_present();
    gpio_set_level(DRV_POWER_GPIO_CHRG_EN, present);

    gpio_config_t chrg_cfg = {
        .pin_bit_mask = (1ULL << DRV_POWER_GPIO_CHRG_EN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&chrg_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_LOGI(TAG, "VCC_DET=GPIO%d (%s), CHRG_EN=GPIO%d", DRV_POWER_GPIO_VCC_DET,
             present ? "externa" : "bateria", DRV_POWER_GPIO_CHRG_EN);
    return ESP_OK;
}

bool drv_power_vcc_present(void)
{
    return gpio_get_level(DRV_POWER_GPIO_VCC_DET) != 0;
}

void drv_power_charger_enable(bool enable)
{
    gpio_set_level(DRV_POWER_GPIO_CHRG_EN, enable ? 1 : 0);
}

esp_err_t drv_power_vcc_irq_start(drv_power_vcc_cb_t cb)
{
    s_vcc_cb = cb;

    esp_err_t ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ret = gpio_isr_handler_add(DRV_POWER_GPIO_VCC_DET, power_vcc_isr, NULL);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = esp_sleep_enable_gpio_wakeup();
    if (ret != ESP_OK) {
        return ret;
    }
    drv_power_vcc_irq_arm(drv_power_vcc_present());
    return ESP_OK;
}

void drv_power_vcc_irq_arm(bool present)
{
    gpio_wakeup_enable(DRV_POWER_GPIO_VCC_DET, present ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    gpio_intr_enable(DRV_POWER_GPIO_VCC_DET);
}

void drv_power_vcc_irq_disarm(void)
{
    gpio_intr_disable(DRV_POWER_GPIO_VCC_DET);
    gpio_wakeup_disable(DRV_POWER_GPIO_VCC_DET);
}

esp_err_t drv_power_set_low_power(bool enable)
{
#if CONFIG_PM_ENABLE
    esp_pm_config_t cfg = {
        .max_freq_mhz = POWER_CPU_FREQ_MAX_MHZ,
        .min_freq_mhz = enable ? POWER_CPU_FREQ_MIN_MHZ : POWER_CPU_FREQ_MAX_MHZ,
        .light_sleep_enable = enable,
    };
    esp_err_t ret = esp_pm_configure(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_pm_configure: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "Bajo consumo %s", enable ? "habilitado (light-sleep automatico)" : "deshabilitado");
    return ESP_OK;
#else
    (void)enable;
    ESP_LOGW(TAG, "CONFIG_PM_ENABLE deshabilitado: sin bajo consumo");
    return ESP_ERR_NOT_SUPPORTED;
#endif
}
