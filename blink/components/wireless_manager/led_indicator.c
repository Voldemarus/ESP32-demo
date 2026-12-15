#include "led_indicator.h"

/* FreeRTOS — строго первым */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "led_ind";

#define BLINK_ON_MS 300
#define BLINK_OFF_MS 300
#define BLINK_PAUSE_MS 2000

/* Состояние */
static int s_ind_gpio = -1;
static int s_err_gpio = -1;
static uint32_t s_blink_period_ms = 1000;
static volatile bool s_wifi_connected = false;
static volatile bool s_error_active = false;
static uint8_t s_led_state = 0;

static TaskHandle_t s_err_task = NULL;
static TaskHandle_t s_toggle_task = NULL;

/* ---------- Задача индикации ошибок ---------- */

static void err_blink_task(void *arg)
{
    uint32_t count;
    while (1)
    {
        if (xTaskNotifyWait(0, 0xFFFFFFFF, &count, portMAX_DELAY) == pdTRUE)
        {
            // ESP_LOGI("led_ind", "err_blink_task: count=%lu", (unsigned long)count);
            s_error_active = true;
            for (uint32_t i = 0; i < count; i++)
            {
                gpio_set_level(s_err_gpio, 1);
                vTaskDelay(pdMS_TO_TICKS(BLINK_ON_MS));
                gpio_set_level(s_err_gpio, 0);
                vTaskDelay(pdMS_TO_TICKS(BLINK_OFF_MS));
            }
            vTaskDelay(pdMS_TO_TICKS(BLINK_PAUSE_MS));
            gpio_set_level(s_err_gpio, 0);
            s_error_active = false;
        }
    }
}

/* ---------- Периодическая индикация «жив/подключено» ---------- */

static void toggle_task(void *arg)
{
    while (1)
    {
        if (!s_error_active)
        {
            if (!s_wifi_connected)
            {
                /* нет сети — мигаем встроенным */
                gpio_set_level(s_ind_gpio, s_led_state);
                gpio_set_level(s_err_gpio, 0);
            }
            else
            {
                /* есть сеть — встроенный горит, внешний мигает */
                gpio_set_level(s_ind_gpio, 1);
                gpio_set_level(s_err_gpio, s_led_state);
            }
        }
        s_led_state = !s_led_state;
        vTaskDelay(pdMS_TO_TICKS(s_blink_period_ms));
    }
}

/* ---------- Публичное API ---------- */

esp_err_t led_indicator_init(int indicator_gpio, int error_blink_gpio,
                             uint32_t blink_period_ms)
{
    s_ind_gpio = indicator_gpio;
    s_err_gpio = error_blink_gpio;
    s_blink_period_ms = blink_period_ms ? blink_period_ms : 1000;

    ESP_LOGI(TAG, "configuring GPIO %d (ind) / %d (err)",
             s_ind_gpio, s_err_gpio);

    gpio_reset_pin(s_ind_gpio);
    gpio_reset_pin(s_err_gpio);
    gpio_set_direction(s_ind_gpio, GPIO_MODE_OUTPUT);
    gpio_set_direction(s_err_gpio, GPIO_MODE_OUTPUT);

    BaseType_t ok = xTaskCreate(err_blink_task, "err_blink", 2048,
                                NULL, 5, &s_err_task);
    if (ok != pdPASS)
        return ESP_ERR_NO_MEM;

    ESP_LOGI("led_ind", "init: ind=%d err=%d period=%lu",
             indicator_gpio, error_blink_gpio, (unsigned long)blink_period_ms);

    ok = xTaskCreate(toggle_task, "led_toggle", 2048,
                     NULL, 4, &s_toggle_task);
    if (ok != pdPASS)
        return ESP_ERR_NO_MEM;

    return ESP_OK;
}

void led_indicator_set_wifi_connected(bool connected)
{
    s_wifi_connected = connected;

    /* Мгновенная реакция на «есть сеть» (как в оригинале) */
    if (connected)
    {
        gpio_set_level(s_ind_gpio, 1);
        gpio_set_level(s_err_gpio, 0);
    }
}

void led_indicator_report_error(int blink_count)
{
    // ESP_LOGI("led_ind", "report_error(%d), s_err_task=%p",
    //          blink_count, (void *)s_err_task);
    if (s_err_task && blink_count > 0)
    {
        xTaskNotify(s_err_task, (uint32_t)blink_count, eSetValueWithOverwrite);
    }
}
