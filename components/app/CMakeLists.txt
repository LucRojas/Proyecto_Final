idf_component_register(

    SRCS

        "app.c"
        "sensor/sensor_filter.c"
        "sensor/sensor_conv.c"
        "sensor/sensor_cal.c"
        "cal/cal_nvs.c"

        "tasks/task_system.c"
        "tasks/task_sensor.c"
        "tasks/task_display.c"
        "tasks/task_power.c"
        "tasks/task_connect.c"
        "tasks/task_mqtt.c"

        "mqtt/mqtt_json.c"

    INCLUDE_DIRS

        "."
        "cal"
        "mensajes"
        "mqtt"
        "sensor"
        "tasks"

    REQUIRES

        hardware
        drivers
        services
        driver
        mqtt
        json
        nvs_flash
        esp_netif
        esp_timer
        lwip

)