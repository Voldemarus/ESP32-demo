#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <esp_err.h>

esp_err_t led_indicator_init(int indicator_gpio, int error_blink_gpio,
                             uint32_t blink_period_ms);

void led_indicator_set_wifi_connected(bool connected);

/* Асинхронно: отправляет уведомление задаче индикации ошибок. */
void led_indicator_report_error(int blink_count);
