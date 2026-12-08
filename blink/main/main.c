/* Blink Example with WiFi STA and LED error indication
 *
 * Индикация ошибок Wi-Fi внешним светодиодом (BLINK_GPIO_2):
 *   Число миганий (интервал 0.3 с, затем пауза 2 с):
 *     1 — Неизвестная ошибка
 *     2 — Сеть (AP) не найдена ................ WIFI_REASON_NO_AP_FOUND
 *     3 — Ошибка аутентификации (неверный пароль) WIFI_REASON_AUTH_FAIL
 *     4 — Таймаут 4-way handshake ............. WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT
 *     5 — Ошибка ассоциации ................... WIFI_REASON_ASSOC_FAIL
 *
 * Индикация выполняется в отдельной задаче и не блокирует остальные.
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>

/* FreeRTOS — строго первым */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

/* Остальные заголовки ESP-IDF */
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "mdns.h"
#include "esp_http_server.h"
#include "driver/i2c_master.h"

#include "PulsOximeter.h"
#include "BME280.h"

static const char *TAG = "Dushnila";

#define BLINK_GPIO CONFIG_BLINK_GPIO
#define BLINK_GPIO_2 CONFIG_BLINK_GPIO_2

/* Версия прошивки. Можно переопределить на этапе сборки:
 *   idf.py -DFIRMWARE_VERSION=\"1.2.3\" build
 * или автоматически из git-тега в CMakeLists.txt */
#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "1.0"
#endif

/* Fallback-имена для mDNS, если не заданы в Kconfig */
#ifdef CONFIG_MDNS_HOST_NAME
#define MDNS_HOSTNAME CONFIG_MDNS_HOST_NAME
#else
#define MDNS_HOSTNAME "dushnila"
#endif
#ifdef CONFIG_MDNS_INSTANCE_NAME
#define MDNS_INSTANCE CONFIG_MDNS_INSTANCE_NAME
#else
#define MDNS_INSTANCE "Dushnila"
#endif

/* Биты группы событий Wi-Fi */
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1

static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 0;
static uint8_t s_led_state = 0;
static volatile bool s_error_blink_active = false;
static TaskHandle_t s_err_blink_task = NULL;
static volatile bool s_wifi_connected = false;

/* Конфигурация подключенного оборудования */
static uint8_t HW_BME_280 = 0;  /* температура и влажность */
static uint8_t HW_SGD40 = 0;    /* датчик газа */
static uint8_t HW_MAX30102 = 0; /* пульсоксиметр */

static pulseoximeter_reading_t oxygen_reading; /* данные пуольсоксиметра */

static httpd_handle_t server = NULL;

/* ==================================================================
 *  Индикация ошибок Wi-Fi (не блокирует другие задачи)
 * ================================================================== */

/**
 * @brief Задача фоновой индикации ошибок внешним светодиодом.
 *
 * Ждёт уведомления бесконечно (без нагрузки на CPU). По получении
 * мигает `BLINK_GPIO_2` 0.3 с вкл / 0.3 с выкл нужное число раз,
 * затем держит паузу 2 с. На время индикации взводит флаг
 * `s_error_blink_active`, чтобы основной цикл не конфликтовал за пин.
 */
static void err_blink_task(void *arg)
{
    uint32_t count;
    while (1)
    {
        if (xTaskNotifyWait(0, 0xFFFFFFFF, &count, portMAX_DELAY) == pdTRUE)
        {
            s_error_blink_active = true;
            for (uint32_t i = 0; i < count; i++)
            {
                gpio_set_level(BLINK_GPIO_2, 1);
                vTaskDelay(pdMS_TO_TICKS(300));
                gpio_set_level(BLINK_GPIO_2, 0);
                vTaskDelay(pdMS_TO_TICKS(300));
            }
            vTaskDelay(pdMS_TO_TICKS(2000));

            /* Возвращаем пин в согласованное состояние */
            gpio_set_level(BLINK_GPIO_2, 0);
            s_error_blink_active = false;
        }
    }
}

/**
 * @brief Запустить индикацию ошибки Wi-Fi — мигание N раз.
 *
 * Функция НЕ блокирует вызывающий код: она лишь отправляет уведомление
 * задаче `err_blink_task`, которая выполнит мигание в фоне.
 *
 * Соответствие количества миганий типу ошибки:
 *   1 — неизвестная ошибка
 *   2 — сеть (AP) не найдена
 *   3 — ошибка аутентификации (неверный пароль)
 *   4 — таймаут 4-way handshake (неверный пароль/шифрование)
 *   5 — ошибка ассоциации
 *
 * @param blink_count число миганий (0 — ничего не делать)
 */
static void report_wifi_error(int blink_count)
{
    if (s_err_blink_task == NULL || blink_count <= 0)
    {
        return;
    }

    static const char *err_messages[] = {
        "неизвестная ошибка",
        "сеть (AP) не найдена",
        "ошибка аутентификации (неверный пароль)",
        "таймаут 4-way handshake (неверный пароль/шифрование)",
        "ошибка ассоциации",
    };

    int idx = blink_count - 1;
    if (idx >= 0 && idx < (int)(sizeof(err_messages) / sizeof(err_messages[0])))
    {
        ESP_LOGW(TAG, "Wi-Fi error (%d blink(s)): %s",
                 blink_count, err_messages[idx]);
    }

    xTaskNotify(s_err_blink_task, (uint32_t)blink_count, eSetValueWithOverwrite);
}

/* ==================================================================
 *  GPIO и основной цикл
 * ================================================================== */

static void configure_led(void)
{
    ESP_LOGI(TAG, "Configuring GPIO LEDs");
    gpio_reset_pin(BLINK_GPIO);
    gpio_reset_pin(BLINK_GPIO_2);
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_direction(BLINK_GPIO_2, GPIO_MODE_OUTPUT);
}

static void blink_led(void)
{
    /* Не мешаем задаче индикации ошибок */
    if (s_error_blink_active)
        return;

    if (!s_wifi_connected)
    {
        /* нет соединения — мигаем встроенным светодиодом */
        gpio_set_level(BLINK_GPIO, s_led_state);
        gpio_set_level(BLINK_GPIO_2, 0);
    }
    else
    {
        /* есть соединение — мигаем внешним светодиодом */
        gpio_set_level(BLINK_GPIO, 1);
        gpio_set_level(BLINK_GPIO_2, s_led_state);
    }
}

/** Включаем светодиод на плате, выключаем внешний индикатор ошибок */
static void turn_on_wifi_indicator(void)
{
    gpio_set_level(BLINK_GPIO, 1);
    gpio_set_level(BLINK_GPIO_2, 0);
    s_wifi_connected = true;
}

/* ==================================================================
 *  Wi-Fi STA
 * ================================================================== */

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "WiFi disconnected, reason=%d", ev->reason);
        s_wifi_connected = false;

        switch (ev->reason)
        {
        case WIFI_REASON_NO_AP_FOUND:
            report_wifi_error(2);
            break;
        case WIFI_REASON_AUTH_FAIL:
            report_wifi_error(3);
            break;
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
            report_wifi_error(4);
            break;
        case WIFI_REASON_ASSOC_FAIL:
            report_wifi_error(5);
            break;
        default:
            report_wifi_error(1);
            break;
        }

        if (ev->reason == WIFI_REASON_AUTH_FAIL ||
            ev->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT)
        {
            ESP_LOGE(TAG, "Authentication failed. Check SSID/password.");
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
            return;
        }

        if (s_retry_num < 5)
        {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "попытка переподключения к WiFi (%d/5)", s_retry_num);
        }
        else
        {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        turn_on_wifi_indicator();
    }
}

int wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    /* Инициализация NVS — обязательна для Wi-Fi */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler,
                                                        NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = CONFIG_WIFI_NAME,
            .password = CONFIG_WIFI_PASSWORD,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /* Здесь НЕ используем ESP_ERROR_CHECK: неверный пароль — это
       штатная ошибка, а не повод для перезагрузки. */
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(err));
        report_wifi_error(1);
        return 0;
    }

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "wifi_init_sta: подключение к SSID '%s'", CONFIG_WIFI_NAME);

    /* Ждём исход: подключились или исчерпали попытки */
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, portMAX_DELAY);
    if (bits & WIFI_CONNECTED_BIT)
    {
        ESP_LOGI(TAG, "Подключен к %s", CONFIG_WIFI_NAME);
        return 1;
    }

    ESP_LOGE(TAG, "Не удалось подключиться к %s", CONFIG_WIFI_NAME);
    return 0;
}

/* ==================================================================
 *  Настройка Bonjour (он же mDNS)
 * ================================================================== */

/* Добавляет имя модуля в строку, разделяя пробелом.
   Корректно работает с усечением буфера. */
static void append_module(char *buf, size_t size, size_t *pos, const char *name)
{
    if (*pos >= size - 1)
    {
        return; /* места нет — выходим */
    }
    int n = snprintf(buf + *pos, size - *pos, "%s%s",
                     (*pos > 0) ? " " : "", name);
    if (n > 0)
    {
        *pos += (size_t)n;
        if (*pos >= size)
        { /* при усечении snprintf вернул "сколько хотелось" */
            *pos = size - 1;
        }
    }
}

/**
 * Инициализация службы mDNS (Bonjour).
 * Возвращает 1 при успешном завершении и 0 при ошибке.
 */
uint8_t start_mdns_service(void)
{
    esp_err_t err = mdns_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Ошибка инициализации mDNS: %s", esp_err_to_name(err));
        return 0;
    }

    mdns_hostname_set(MDNS_HOSTNAME);
    mdns_instance_name_set(MDNS_INSTANCE);

    /* Собираем строку конфигурации оборудования */
    char hardware_string[128] = {0};
    size_t pos = 0;
    if (HW_BME_280)
        append_module(hardware_string, sizeof(hardware_string), &pos, "BME280");
    if (HW_SGD40)
        append_module(hardware_string, sizeof(hardware_string), &pos, "SGD40");
    if (HW_MAX30102)
        append_module(hardware_string, sizeof(hardware_string), &pos, "MAX30102");

    if (hardware_string[0] == '\0')
    {
        snprintf(hardware_string, sizeof(hardware_string), "None");
    }
    ESP_LOGI(TAG, "Hardware: [%s]", hardware_string);

    /* Настраиваем параметры сервиса.
     * TODO: FIRMWARE_VERSION можно автоматически подставлять из git-тега
     *       через CMake (add_compile_definitions). Пока — #define выше. */
    mdns_txt_item_t serviceTextData[] = {
        {"board", "esp32"},
        {"version", FIRMWARE_VERSION},
        {"hardware", hardware_string},
    };
    size_t txt_count = sizeof(serviceTextData) / sizeof(serviceTextData[0]);

    /* Запускаем сервис в локальную сеть */
    err = mdns_service_add("ESP32-Web-Service", "_http", "_tcp", 8080,
                           serviceTextData, txt_count);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "mdns_service_add failed: %s", esp_err_to_name(err));
        return 0;
    }

    ESP_LOGI(TAG, "mDNS service started");
    return 1;
}

/* ==================================================================
 *  Web-сервер
 * ================================================================== */

/* Остановка веб-сервера */
void stop_webserver(httpd_handle_t server)
{
    if (server)
    {
        httpd_stop(server);
        ESP_LOGI(TAG, "Веб-сервер остановлен");
    }
}

/* HTML-страница для отдачи (можно вынести в отдельный файл) */
static const char *html_page =
    "<!DOCTYPE html><html><head><title>ESP32 Web Server</title></head>"
    "<body><h1>ESP32 Web Server</h1>"
    "<p>Светодиод: <a href=\"/led?state=on\">ВКЛ</a> | <a href=\"/led?state=off\">ВЫКЛ</a></p>"
    "<p>OxyGen: <a href=\"/oxygen\">Read GY-MAX30102L</a><p>"
    "</body></html>";

/* Обработчик GET-запроса для "/" */
static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html_page, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* Структура для регистрации URI */
static const httpd_uri_t root_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = root_get_handler,
    .user_ctx = NULL};

/* обработчик запроса для пульсоксиметра */
static esp_err_t pulse_get_handler(httpd_req_t *req)
{
    float oxygen = oxygen_reading.oxygen;
    float pulse = oxygen_reading.heart_rate;
    // uint64_t time = oxygen_reading.timestamp_us;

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

/* Обработчик GET-запроса для "/led" */
static esp_err_t led_get_handler(httpd_req_t *req)
{
    char buf[100];
    size_t buf_len = httpd_req_get_url_query_len(req) + 1;

    if (buf_len > 1)
    {
        if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK)
        {
            char param[32];
            if (httpd_query_key_value(buf, "state", param, sizeof(param)) == ESP_OK)
            {
                if (strcmp(param, "on") == 0)
                {
                    gpio_set_level(BLINK_GPIO, 1); // Включаем светодиод
                }
                else if (strcmp(param, "off") == 0)
                {
                    gpio_set_level(BLINK_GPIO, 0); // Выключаем светодиод
                }
            }
        }
    }
    // Отправляем простой ответ
    const char *resp = "OK";
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static const httpd_uri_t led_uri = {
    .uri = "/led",
    .method = HTTP_GET,
    .handler = led_get_handler,
    .user_ctx = NULL};

static const httpd_uri_t oxygen_uri = {
    .uri = "/oxygen",
    .method = HTTP_GET,
    .handler = pulse_get_handler,
    .user_ctx = NULL};

httpd_handle_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;

    if (httpd_start(&server, &config) == ESP_OK)
    {
        // Регистрация всех обработчиков
        httpd_register_uri_handler(server, &root_uri);
        httpd_register_uri_handler(server, &led_uri);
        httpd_register_uri_handler(server, &oxygen_uri);

        ESP_LOGI(TAG, "Запущен Web-сервер  на порту %d", config.server_port);

        return server;
    }
    return NULL;
}

/* ==================================================================
    Настройка i2C
 * =================================================================== */

void setup_i2c()
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = 21,
        .scl_io_num = 22,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    ESP_LOGI("SCAN", "###### Scan started!");
    for (uint8_t addr = 1; addr < 127; addr++)
    {
        if (i2c_master_probe(bus, addr, 50) == ESP_OK)
        {
            ESP_LOGI("SCAN", ">>> Found I2C device at 0x%02X", addr);
        }
    }

    ESP_LOGI("SCAN", "###### Scan finished!");

    /* Проверяем наличие периферийных устройств */
    esp_err_t err = 0;
    err = bme280_init(bus);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "BME280 не найден: %s", esp_err_to_name(err));
    }
    else
    {
        HW_BME_280 = 1;
        // контрольный запрос данных от сенсора
        bme280_reading_t reading;
        bme280_get_reading(&reading);
        
    }

    err = pulsoximeter_init(bus);
    if (err != ESP_OK)
    {
        ESP_LOGE("APP", "Пульсоксиметр не найден: %s", esp_err_to_name(err));
    }
    else
    {
        // пульсокисметр найден и инициализирован
        HW_MAX30102 = 1;
    }
}

/* ==================================================================
 *  Точка входа
 * ================================================================== */

void app_main(void)
{
    configure_led();
    setup_i2c();

    /* Задачу индикации запускаем ДО Wi-Fi, чтобы она была готова
       принимать уведомления об ошибках. */
    xTaskCreate(err_blink_task, "err_blink", 2048, NULL, 5, &s_err_blink_task);

    /* Поднимаем WiFi соединение */
    if (!wifi_init_sta())
    {
        ESP_LOGE(TAG, "WiFi не подключен — работает только индикация ошибок");
        /* app_main завершится, но err_blink_task продолжит работу */
        return;
    }

    /* Если удалось — активируем локальный сервис */
    if (!start_mdns_service())
    {
        ESP_LOGW(TAG, "mDNS не запущен, продолжаем без него");
    }

    server = start_webserver(); // Запускаем веб-сервер

    /* Основной цикл: мигаем индикатором в соответствии с состоянием */
    while (1)
    {
        // загрузка текущих данных из пульсоксиметра
        pulsoximeter_get_reading(&oxygen_reading);
        if (oxygen_reading.valid)
        {
            // Текущие данные считаны, могут быть отправлены на сервер по запросу
            ESP_LOGI("APP", "SpO2 = %.1f %%  (t=%lld us)", oxygen_reading.oxygen, oxygen_reading.timestamp_us);
        }
        else if (oxygen_reading.error == ESP_ERR_PULSOX_FIFO_EMPTY)
        {
            // штатная ситуация: данных ещё нет
        }
        else if (oxygen_reading.error == ESP_ERR_PULSOX_SIGNAL_INVALID)
        {
            ESP_LOGW("APP", "No finger / weak signal");
        }
        else
        {
            ESP_LOGE("APP", "Read error: %s", esp_err_to_name(oxygen_reading.error));
        }

        blink_led();
        s_led_state = !s_led_state;
        vTaskDelay(pdMS_TO_TICKS(CONFIG_BLINK_PERIOD));
    }
}