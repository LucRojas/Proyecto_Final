idf_component_register(
    SRCS "drv_i2c.c"
         "drv_u8g2.c"
         "drv_oled.c"
         "drv_ads1115.c"
         "drv_ds18b20.c"
         "drv_power.c"
    INCLUDE_DIRS "."
    REQUIRES hardware driver esp_pm esp_hw_support u8g2 espressif__ds18b20 espressif__onewire_bus
)
