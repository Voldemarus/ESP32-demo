idf_component_register(
    SRCS
        "wireless_manager.c"
        "wifi_sta.c"
        "mdns_service.c"
        "webserver.c"
        "led_indicator.c"
    INCLUDE_DIRS      "include"
    PRIV_INCLUDE_DIRS "private_include"
    PRIV_REQUIRES
        esp_wifi
        esp_event
        esp_netif
        nvs_flash
        mdns
        esp_http_server
        esp_driver_gpio
)
