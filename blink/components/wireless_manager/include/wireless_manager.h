#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <esp_err.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Колбэк для получения свежих показаний пульсоксиметра.
     * Возвращает true, если данные валидны. */
    typedef bool (*wireless_get_oxygen_cb_t)(float *oxygen, float *pulse);

    typedef struct
    {
        /* Wi-Fi */
        const char *ssid;
        const char *password;

        /* mDNS */
        const char *mdns_hostname;
        const char *mdns_instance;
        const char *firmware_version;

        /* Web */
        uint16_t web_port;

        /* Наличие периферии (для TXT-записей mDNS) */
        bool has_bme280;
        bool has_scd40;
        bool has_max30102;

        /* Индикация */
        int indicator_gpio;   /* встроенный LED — «есть сеть» */
        int error_blink_gpio; /* внешний LED — число миганий = код ошибки */
        uint32_t blink_period_ms;

        /* Данные с пульсоксиметра для эндпоинта /oxygen */
        wireless_get_oxygen_cb_t get_oxygen;
    } wireless_manager_config_t;

    /* Запуск всей сетевой подсистемы: LED → Wi-Fi → mDNS → Web.
     * Возвращает ESP_OK, если web-сервер поднят.
     * При ошибке Wi-Fi задача индикации остаётся рабочей. */
    esp_err_t wireless_manager_start(const wireless_manager_config_t *cfg);

    bool wireless_manager_is_connected(void);
    bool wireless_manager_is_webserver_running(void);

#ifdef __cplusplus
}
#endif
