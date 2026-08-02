idf_component_register(
    SRCS "drv_flash.c"
         "drv_i2c.c"
         "drv_u8g2.c"
         "drv_ssd1306.c"
         "drv_ads1115.c"
         "drv_ds18b20.c"
    INCLUDE_DIRS "."
    REQUIRES esp_partition driver u8g2-master espressif__ds18b20 espressif__onewire_bus
)