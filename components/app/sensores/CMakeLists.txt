idf_component_register(
    SRCS "sens_ds18b20.c"
    INCLUDE_DIRS "."
    REQUIRES freertos driver onewire_bus ds18b20
)