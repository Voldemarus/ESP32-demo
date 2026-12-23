/**
 * SCD40.c - Компонент для работы с датчиком CO2 SCD40
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 */

#include "SCD40.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include <string.h>
#include <math.h>

// Возвращает ESP_OK при обнаружении SCD40, иначе — ESP_ERR_SCD40_NOT_FOUND
esp_err_t scd40_init(i2c_master_bus_handle_t bus_handle)
{

    return ESP_OK;
}

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_SCD40_FIFO_EMPTY
void scd40_get_reading(scd40_reading_t *reading)
{
}

/* Включает/выключает вывод сырых IR-отсчётов в лог (для отладки PPG).
 * Запускает отдельную задачу с частотой дискретизации датчика. */
esp_err_t scd40_start_ppg_debug(uint32_t sample_rate_hz)
{
    return ESP_OK;
}

esp_err_t scd40_stop_ppg_debug(void)
{
    return ESP_OK;
}
