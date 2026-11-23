/**
 * @file drv_u8g2.c
 * @brief Callbacks de u8g2 sobre drv_i2c.
 *
 * @author Luciano Rojas
 * @date 2025-07
 */

#include "drv_u8g2.h"
#include "drv_i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define U8G2_I2C_BUF_LEN 32 /* u8g2 manda bloques de hasta 24 bytes + byte de control */

static uint8_t s_buf[U8G2_I2C_BUF_LEN];
static uint8_t s_len;
static uint8_t s_addr;

uint8_t drv_u8g2_cb_i2c(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
    switch (msg) {
        case U8X8_MSG_BYTE_INIT:
            return 1; /* el bus ya lo inicializa drv_i2c */

        case U8X8_MSG_BYTE_START_TRANSFER:
            s_addr = u8x8_GetI2CAddress(u8x8) >> 1;
            s_len = 0;
            return 1;

        case U8X8_MSG_BYTE_SEND:
            if (s_len + arg_int > sizeof(s_buf)) {
                return 0;
            }
            memcpy(s_buf + s_len, arg_ptr, arg_int);
            s_len += arg_int;
            return 1;

        case U8X8_MSG_BYTE_END_TRANSFER:
            return (drv_i2c_write(s_addr, s_buf, s_len) == ESP_OK) ? 1 : 0;

        case U8X8_MSG_BYTE_SET_DC:
            return 1;

        default:
            return 0;
    }
}

uint8_t drv_u8g2_cb_delay(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
    switch (msg) {
        case U8X8_MSG_GPIO_AND_DELAY_INIT:
            return 1;

        case U8X8_MSG_DELAY_MILLI:
            /* Con tick de 10 ms: redondeo hacia arriba + 1 tick para esperar al menos arg_int ms. */
            vTaskDelay((arg_int + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS + 1);
            return 1;

        default:
            return 0;
    }
}
