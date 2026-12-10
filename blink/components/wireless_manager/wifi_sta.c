#include "wifi_sta.h"

/* FreeRTOS — строго первым */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_log.h"

static const char *TAG = "wifi_sta";

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1

static EventGroupHandle_t s_events;
static int s_retry_num = 0;
static volatile bool s_connected = false;
static dushnila_wifi_cfg_t s_cfg;
static bool s_cfg_set = false;

/* ---------- Event handler ---------- */

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
        return;
    }

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
    {
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
        ESP_LOGW(TAG, "disconnected, reason=%d", ev->reason);

        s_connected = false;
        if (s_cfg_set && s_cfg.on_disconnected)
            s_cfg.on_disconnected();

        int blink = 1;
        const char *msg = "unknown";
        switch (ev->reason)
        {
        case WIFI_REASON_NO_AP_FOUND:
            blink = 2;
            msg = "AP not found";
            break;
        case WIFI_REASON_AUTH_FAIL:
            blink = 3;
            msg = "auth failed";
            break;
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
            blink = 4;
            msg = "4-way handshake timeout";
            break;
        case WIFI_REASON_ASSOC_FAIL:
            blink = 5;
            msg = "assoc failed";
            break;
        default:
            break;
        }
        ESP_LOGW(TAG, "Wi-Fi error: %s (%d blink)", msg, blink);
        if (s_cfg_set && s_cfg.on_error)
            s_cfg.on_error(blink);

        if (ev->reason == WIFI_REASON_AUTH_FAIL ||
            ev->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT)
        {
            ESP_LOGE(TAG, "auth failed. Check SSID/password.");
            xEventGroupSetBits(s_events, WIFI_FAIL_BIT);
            return;
        }

        if (s_retry_num < 5)
        {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "reconnect %d/5", s_retry_num);
        }
        else
        {
            xEventGroupSetBits(s_events, WIFI_FAIL_BIT);
        }
        return;
    }

    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_retry_num = 0;
        s_connected = true;
        xEventGroupSetBits(s_events, WIFI_CONNECTED_BIT);
        if (s_cfg_set && s_cfg.on_connected)
            s_cfg.on_connected();
    }
}

/* ---------- Публичное API ---------- */

esp_err_t wifi_sta_start(const dushnila_wifi_cfg_t *cfg)
{
    s_cfg = *cfg;
    s_cfg_set = true;

    s_events = xEventGroupCreate();
    if (!s_events)
        return ESP_ERR_NO_MEM;

    /* NVS обязательна для Wi-Fi */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK)
        return ret;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wcfg = {0};

    strncpy((char *)wcfg.sta.ssid,
            (const char *)cfg->ssid,
            sizeof(wcfg.sta.ssid) - 1);

    strncpy((char *)wcfg.sta.password,
            (const char *)cfg->password,
            sizeof(wcfg.sta.password) - 1);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /* Не используем ESP_ERROR_CHECK: неверный пароль — штатная ошибка */
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wcfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_wifi_set_config: %s", esp_err_to_name(err));
        if (cfg->on_error)
            cfg->on_error(1);
        return err;
    }

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "connecting to SSID '%s'", cfg->ssid);

    EventBits_t bits = xEventGroupWaitBits(s_events,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, portMAX_DELAY);
    if (bits & WIFI_CONNECTED_BIT)
    {
        ESP_LOGI(TAG, "connected to %s", cfg->ssid);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "cannot connect to %s", cfg->ssid);
    return ESP_FAIL;
}

bool wifi_sta_is_connected(void)
{
    return s_connected;
}
