idf_component_register(
    SRCS "drv_flash.c"
         "drv_i2c.c"
         "drv_u8g2.c"
         "drv_ssd1306.c"
         "drv_ads1115.c"
         "drv_ds18b20.c"
         "drv_wifi.c"
         "drv_dns.c"
         "drv_power.c"
    INCLUDE_DIRS "."
    REQUIRES esp_partition driver esp_pm esp_hw_support u8g2-master espressif__ds18b20 espressif__onewire_bus esp_wifi esp_netif esp_event esp_http_server nvs_flash lwip esp_timer
    EMBED_TXTFILES "drv_wifi_portal.html" "drv_wifi_success.html"
)