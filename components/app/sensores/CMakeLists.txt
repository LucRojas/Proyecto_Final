idf_component_register(
    SRCS
        "sens_ds18b20.c"
        "sens_turb0189.c"
        "sens_TDS.c"
        "sens_pH4502.c"
    INCLUDE_DIRS "."
    REQUIRES freertos driver onewire_bus ds18b20 drivers
)