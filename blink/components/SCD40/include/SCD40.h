/**
 * SCD40.h - заголовочный файл для работы с датчиком CO2
 *                  SCD40
 *
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 */

#pragma once

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

// Собственные коды ошибок компонента (вне системного диапазона ESP-IDF)
#define ESP_ERR_SCD40_NOT_FOUND (ESP_ERR_INVALID_STATE)         // сенсор не отвечает / неверный PART_ID
#define ESP_ERR_SCD40_FIFO_EMPTY (ESP_ERR_NOT_FOUND)            // в FIFO пока нет данных
#define ESP_ERR_SCD40_NOT_INITIALIZED (ESP_ERR_INVALID_STATE)   // init() не вызывался
#define ESP_ERR_SCD40_SIGNAL_INVALID (ESP_ERR_INVALID_RESPONSE) // AC-компонента слишком мала

typedef struct
{
    bool valid;        // true, если данные (CO2, T, RH) получены и корректны
    bool data_ready;   // true, если датчик сообщил о готовности нового набора данных
    esp_err_t error;   // ESP_OK или причина, если данные не получены
    float co2;         // уровень CO2, ppm
    float temperature; // температура, °C
    float humidity;    // относительная влажность, %RH
} scd40_reading_t;

// Возвращает ESP_OK при обнаружении SCD40, иначе — ESP_ERR_SCD40_NOT_FOUND
esp_err_t scd40_init(i2c_master_bus_handle_t bus_handle);

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_SCD40_FIFO_EMPTY
void scd40_get_reading(scd40_reading_t *reading);

/* Включает/выключает вывод сырых IR-отсчётов в лог (для отладки PPG).
 * Запускает отдельную задачу с частотой дискретизации датчика. */
esp_err_t scd40_start_ppg_debug(uint32_t sample_rate_hz);
esp_err_t scd40_stop_ppg_debug(void);
