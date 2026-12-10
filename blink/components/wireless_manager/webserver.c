#include "webserver.h"

/* FreeRTOS — строго первым */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "webserver";

static httpd_handle_t s_server = NULL;
static dushnila_webserver_config_t s_cfg;

/* ---------- HTML ---------- */

static const char *html_page =
    "<!DOCTYPE html><html><head><title>ESP32 Web Server</title></head>"
    "<body><h1>ESP32 Web Server</h1>"
    "<p>Светодиод: <a href=\"/led?state=on\">ВКЛ</a> | "
    "<a href=\"/led?state=off\">ВЫКЛ</a></p>"
    "<p>OxyGen: <a href=\"/oxygen\">Read GY-MAX30102L</a></p>"
    "</body></html>";

/* ---------- Handlers ---------- */

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html_page, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t led_get_handler(httpd_req_t *req)
{
    char buf[100];
    size_t len = httpd_req_get_url_query_len(req) + 1;

    if (len > 1 && httpd_req_get_url_query_str(req, buf, len) == ESP_OK)
    {
        char param[32];
        if (httpd_query_key_value(buf, "state", param, sizeof(param)) == ESP_OK)
        {
            if (strcmp(param, "on") == 0)
                gpio_set_level(s_cfg.led_gpio, 1);
            else if (strcmp(param, "off") == 0)
                gpio_set_level(s_cfg.led_gpio, 0);
        }
    }
    httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t oxygen_get_handler(httpd_req_t *req)
{
    float oxygen = 0.0f, pulse = 0.0f;
    if (!s_cfg.get_oxygen || !s_cfg.get_oxygen(&oxygen, &pulse))
    {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    char resp[128];
    int n = snprintf(resp, sizeof(resp),
                     "Насыщение кислородом : %5.2f. пульс : %6.1f",
                     oxygen, pulse);
    if (n < 0 || n >= (int)sizeof(resp))
    {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, resp, n);
    return ESP_OK;
}

static const httpd_uri_t s_root_uri = {.uri = "/", .method = HTTP_GET, .handler = root_get_handler};
static const httpd_uri_t s_led_uri = {.uri = "/led", .method = HTTP_GET, .handler = led_get_handler};
static const httpd_uri_t s_oxygen_uri = {.uri = "/oxygen", .method = HTTP_GET, .handler = oxygen_get_handler};

/* ---------- Публичное API ---------- */

esp_err_t webserver_start(const dushnila_webserver_config_t *cfg)
{
    s_cfg = *cfg;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    if (cfg->port)
        config.server_port = cfg->port;

    if (httpd_start(&s_server, &config) != ESP_OK)
    {
        ESP_LOGE(TAG, "cannot start web server");
        return ESP_FAIL;
    }

    httpd_register_uri_handler(s_server, &s_root_uri);
    httpd_register_uri_handler(s_server, &s_led_uri);
    httpd_register_uri_handler(s_server, &s_oxygen_uri);

    ESP_LOGI(TAG, "web server started on port %d", config.server_port);
    return ESP_OK;
}

void webserver_stop(void)
{
    if (s_server)
    {
        httpd_stop(s_server);
        s_server = NULL;
        ESP_LOGI(TAG, "web server stopped");
    }
}
