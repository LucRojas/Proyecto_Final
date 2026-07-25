idf_component_register(

    SRCS

        "app.c"

        "tasks/task_system.c"
        "tasks/task_sensor.c"
        "tasks/task_display.c"
        "tasks/task_power.c"
        "tasks/task_connect.c"

        "display/app_display.c"

        "sensores/sens_pH4502.c"
        "sensores/sens_TDS.c"
        "sensores/sens_ds18b20.c"
        "sensores/sens_turb0189.c"

    INCLUDE_DIRS

        "."
        "tasks"
        "display"
        "power"
        "sensores"

    REQUIRES

        drivers
        espressif__ds18b20
        espressif__onewire_bus

)