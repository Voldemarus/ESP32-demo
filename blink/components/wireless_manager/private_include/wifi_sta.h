#pragma once

#include <stdbool.h>
#include <esp_err.h>

typedef struct
{
    const char *ssid;
    const char *password;
    void (*on_connected)(void);
    void (*on_disconnected)(void);
    void (*on_error)(int blink_count);
} dushnila_wifi_cfg_t;     /* было: wifi_sta_config_t */

esp_err_t wifi_sta_start(const dushnila_wifi_cfg_t *cfg);
bool      wifi_sta_is_connected(void);
