#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <esp_err.h>

typedef bool (*webserver_get_oxygen_cb_t)(float *oxygen, float *pulse);

typedef struct
{
    uint16_t port;
    int led_gpio;
    webserver_get_oxygen_cb_t get_oxygen;
} dushnila_webserver_config_t;

esp_err_t webserver_start(const dushnila_webserver_config_t *cfg);
void webserver_stop(void);
