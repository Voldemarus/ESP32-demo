idf_component_register(
    SRCS "blink_example_main.c"
    REQUIRES
        esp_common
	esp_gdbstub	# поддержка отладчика без JTAG
        esp_libc        # базовая C-библиотека (заменяет newlib)
        mdns            # протокол Bonjour
        esp_http_server  # Web-сервер
        freertos
        log
        esp_wifi
        nvs_flash
        esp_event
        lwip            # явно, так как не является общим
        esp_netif
        esp_driver_gpio
        esp_timer
)
