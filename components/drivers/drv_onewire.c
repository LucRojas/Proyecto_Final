/**
 * @file drv_onewire.c
 * @brief Bus 1-Wire maestro por GPIO.
 *
 * Tiempos de velocidad estándar de la nota de aplicación 126 de Maxim (us):
 *   escritura 1: bajo A, libre B          lectura: bajo A, muestreo a E, libre F
 *   escritura 0: bajo C, libre D          reset:   bajo H, presencia a I, libre J
 * Solo se protege con sección crítica el tramo en que una interrupción alargaría un nivel bajo
 * o correría el muestreo; la recuperación entre slots no tiene máximo.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "drv_onewire.h"
#include "hardware.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

#define OW_T_A 6
#define OW_T_B 64
#define OW_T_C 60
#define OW_T_D 10
#define OW_T_E 9
#define OW_T_F 55
#define OW_T_H 480
#define OW_T_I 70
#define OW_T_J 410

static portMUX_TYPE s_spinlock = portMUX_INITIALIZER_UNLOCKED;
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_pm_lock;
#endif

static inline void ow_bajo(void)
{
    gpio_set_level(HW_GPIO_DS18B20, 0);
}

static inline void ow_soltar(void)
{
    gpio_set_level(HW_GPIO_DS18B20, 1);
}

static inline int ow_nivel(void)
{
    return gpio_get_level(HW_GPIO_DS18B20);
}

static void ow_escribir_bit(int bit)
{
    portENTER_CRITICAL(&s_spinlock);
    ow_bajo();
    esp_rom_delay_us(bit ? OW_T_A : OW_T_C);
    ow_soltar();
    portEXIT_CRITICAL(&s_spinlock);
    esp_rom_delay_us(bit ? OW_T_B : OW_T_D);
}

static int ow_leer_bit(void)
{
    portENTER_CRITICAL(&s_spinlock);
    ow_bajo();
    esp_rom_delay_us(OW_T_A);
    ow_soltar();
    esp_rom_delay_us(OW_T_E);
    int bit = ow_nivel();
    portEXIT_CRITICAL(&s_spinlock);
    esp_rom_delay_us(OW_T_F);
    return bit;
}

esp_err_t drv_onewire_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << HW_GPIO_DS18B20),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ow_soltar();
    esp_err_t ret = gpio_config(&cfg);
#if CONFIG_PM_ENABLE
    if (ret == ESP_OK && s_pm_lock == NULL) {
        ret = esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "onewire", &s_pm_lock);
    }
#endif
    return ret;
}

void drv_onewire_begin(void)
{
#if CONFIG_PM_ENABLE
    esp_pm_lock_acquire(s_pm_lock);
#endif
}

void drv_onewire_end(void)
{
#if CONFIG_PM_ENABLE
    esp_pm_lock_release(s_pm_lock);
#endif
}

esp_err_t drv_onewire_reset(void)
{
    if (!ow_nivel()) {
        return ESP_ERR_INVALID_STATE;
    }

    ow_bajo();
    esp_rom_delay_us(OW_T_H);

    portENTER_CRITICAL(&s_spinlock);
    ow_soltar();
    esp_rom_delay_us(OW_T_I);
    bool presente = !ow_nivel();
    portEXIT_CRITICAL(&s_spinlock);

    esp_rom_delay_us(OW_T_J);
    return presente ? ESP_OK : ESP_ERR_NOT_FOUND;
}

/* LSB primero. */
void drv_onewire_write_byte(uint8_t byte)
{
    for (int i = 0; i < 8; i++) {
        ow_escribir_bit(byte & 0x01);
        byte >>= 1;
    }
}

uint8_t drv_onewire_read_byte(void)
{
    uint8_t byte = 0;
    for (int i = 0; i < 8; i++) {
        byte |= (uint8_t)(ow_leer_bit() << i);
    }
    return byte;
}

uint8_t drv_onewire_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        for (int j = 0; j < 8; j++) {
            uint8_t mezcla = (crc ^ b) & 0x01;
            crc >>= 1;
            if (mezcla) {
                crc ^= 0x8C; /* polinomio reflejado */
            }
            b >>= 1;
        }
    }
    return crc;
}
