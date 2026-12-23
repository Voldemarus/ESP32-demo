idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        wireless_manager
        esp_driver_i2c
        esp_driver_gpio
        pulsoximeter
        BME280          # датчик температуры/давления/влажности
	SCD40		# датчик CO2 
        esp_common
	    esp_gdbstub	# поддержка отладчика без JTAG
        esp_libc        # базовая C-библиотека (заменяет newlib)
        freertos
        log
        lwip            # явно, так как не является общим
        esp_driver_gpio
        esp_timer     
)
