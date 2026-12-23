#include "wireless_manager.h"

#include "led_indicator.h"
#include "wifi_sta.h"
#include "mdns_service.h"
#include "webserver.h"

#include "esp_log.h"

static const char *TAG = "wireless";

static bool s_web_running = false;

/* ---------- Адаптеры callback'ов Wi-Fi → LED ---------- */

static void on_wifi_connected(void) { led_indicator_set_wifi_connected(true); }
static void on_wifi_disconnected(void) { led_indicator_set_wifi_connected(false); }
static void on_wifi_error(int count)
{
    //    ESP_LOGI("wireless", "on_wifi_error(%d) → led_indicator_report_error", count);
    led_indicator_report_error(count);
}

/* ---------- Публичное API ---------- */

esp_err_t wireless_manager_start(const wireless_manager_config_t *cfg)
{
    /* 1. LED-индикация — до Wi-Fi, чтобы успеть принимать уведомления об ошибках */
    esp_err_t err = led_indicator_init(cfg->indicator_gpio,
                                       cfg->error_blink_gpio,
                                       cfg->blink_period_ms);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "led_indicator_init failed");
        return err;
    }

    /* 2. Wi-Fi STA */
    dushnila_wifi_cfg_t wcfg = {
        .ssid = cfg->ssid,
        .password = cfg->password,
        .on_connected = on_wifi_connected,
        .on_disconnected = on_wifi_disconnected,
        .on_error = on_wifi_error,
    };
    err = wifi_sta_start(&wcfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Wi-Fi init failed (LED error indication only)");
        return err;
    }

    /* 3. mDNS (не критично) */
    dushnila_mdns_service_config_t mcfg = {
        .hostname = cfg->mdns_hostname,
        .instance = cfg->mdns_instance,
        .firmware_version = cfg->firmware_version,
        .http_port = cfg->web_port,
        .has_bme280 = cfg->has_bme280,
        .has_scd40 = cfg->has_scd40,
        .has_max30102 = cfg->has_max30102,
    };
    if (mdns_service_start(&mcfg) != ESP_OK)
    {
        ESP_LOGW(TAG, "mDNS not started, continuing without it");
    }

    /* 4. HTTP-сервер */
    dushnila_webserver_config_t webcfg = {
        .port = cfg->web_port,
        .led_gpio = cfg->indicator_gpio,
        .get_oxygen = cfg->get_oxygen,
    };
    err = webserver_start(&webcfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "web server start failed");
        return err;
    }
    s_web_running = true;
    return ESP_OK;
}

bool wireless_manager_is_connected(void)
{
    return wifi_sta_is_connected();
}

bool wireless_manager_is_webserver_running(void)
{
    return s_web_running;
}
