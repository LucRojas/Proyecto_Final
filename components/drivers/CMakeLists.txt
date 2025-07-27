idf_component_register(
    SRCS "drv_flash.c"
         "drv_i2c.c"
    INCLUDE_DIRS "."
    REQUIRES esp_partition driver
)