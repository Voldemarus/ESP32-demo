#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <esp_err.h>

typedef struct
{
    const char *hostname;
    const char *instance;
    const char *firmware_version;
    uint16_t http_port;

    bool has_bme280;
    bool has_sgd40;
    bool has_max30102;
} dushnila_mdns_service_config_t;

esp_err_t mdns_service_start(const dushnila_mdns_service_config_t *cfg);
