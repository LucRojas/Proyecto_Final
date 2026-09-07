idf_component_register(

    SRCS

        "app.c"

        "tasks/task_system.c"
        "tasks/task_sensor.c"
        "tasks/task_display.c"
        "tasks/task_power.c"
        "tasks/task_connect.c"

    INCLUDE_DIRS

        "."
        "tasks"

    REQUIRES

        drivers
        driver

)