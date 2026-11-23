idf_component_register(
    SRCS "srv_wifi.c"
         "srv_wifi_redes.c"
         "srv_portal.c"
         "srv_dns.c"
         "srv_hora.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi esp_netif esp_event esp_http_server nvs_flash lwip esp_timer
    EMBED_TXTFILES "srv_portal.html" "srv_portal_guardado.html"
)
