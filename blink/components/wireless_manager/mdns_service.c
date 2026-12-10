#include "mdns_service.h"

#include <stdio.h>
#include <string.h>
#include "mdns.h"
#include "esp_log.h"

static const char *TAG = "mdns";

static void append_module(char *buf, size_t size, size_t *pos, const char *name)
{
    if (*pos >= size - 1)
        return;
    int n = snprintf(buf + *pos, size - *pos, "%s%s",
                     (*pos > 0) ? " " : "", name);
    if (n > 0)
    {
        *pos += (size_t)n;
        if (*pos >= size)
            *pos = size - 1;
    }
}

esp_err_t mdns_service_start(const dushnila_mdns_service_config_t *cfg)
{
    esp_err_t err = mdns_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "mdns_init failed: %s", esp_err_to_name(err));
        return err;
    }

    mdns_hostname_set(cfg->hostname);
    mdns_instance_name_set(cfg->instance);

    char hw[128] = {0};
    size_t pos = 0;
    if (cfg->has_bme280)
        append_module(hw, sizeof(hw), &pos, "BME280");
    if (cfg->has_sgd40)
        append_module(hw, sizeof(hw), &pos, "SGD40");
    if (cfg->has_max30102)
        append_module(hw, sizeof(hw), &pos, "MAX30102");
    if (hw[0] == '\0')
        snprintf(hw, sizeof(hw), "None");

    ESP_LOGI(TAG, "hardware: [%s]", hw);

    mdns_txt_item_t txt[] = {
        {"board", "esp32"},
        {"version", cfg->firmware_version},
        {"hardware", hw},
    };
    size_t txt_count = sizeof(txt) / sizeof(txt[0]);

    /* Порт совпадает с web-сервером (раньше был рассинхрон 8080 vs 80) */
    err = mdns_service_add("ESP32-Web-Service", "_http", "_tcp",
                           cfg->http_port, txt, txt_count);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "mdns_service_add: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "mDNS started on port %u", cfg->http_port);
    return ESP_OK;
}
