idf_component_register(
    SRCS "BME280.c"
    REQUIRES esp_driver_i2c esp_timer
    INCLUDE_DIRS "include"
)
