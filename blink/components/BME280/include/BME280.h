/**
 * PulsOximeter.h - заголовочный файл для работы с датчиком BME-280
 *
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

// Собственные коды ошибок компонента (вне системного диапазона ESP-IDF)
#define ESP_ERR_BME280_NOT_FOUND (ESP_ERR_INVALID_STATE)         // сенсор не отвечает / неверный PART_ID
#define ESP_ERR_BME280_READ_ERROR (ESP_ERR_NOT_FOUND)            // ошибка чтения данных
#define ESP_ERR_BME280_NOT_INITIALIZED (ESP_ERR_INVALID_STATE)   // init() не вызывался
#define ESP_ERR_BME280_SIGNAL_INVALID (ESP_ERR_INVALID_RESPONSE) // AC-компонента слишком мала (нет пальца)

// Идентификатор устройства на шине
// #define BME280_PART_ID  0x76
#define BME280_ADDR 0x76

typedef struct
{
    bool valid;           // true, если данные считаны корректно
    esp_err_t error;      // ESP_OK или причина ошибки
    float temperature;    // температура (-273, если нет данных)
    float humidity;       // влажность, (-1, если нет данных)
    float pressure_pa;    // давление в Паскалях
    float pressure_nmg;   // давление в милиметрах ртутного столюа
    int64_t timestamp_us; // метка времени последнего образца
} bme280_reading_t;

// Возвращает ESP_OK при обнаружении ченсора bme280, иначе — ESP_ERR_BME280_NOT_FOUND
esp_err_t bme280_init(i2c_master_bus_handle_t bus_handle);

// программный сброс сенсора, в соответствии с документацией Bosh пишем
// хардкорное значение
void bme280_reset();

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_BME280_READ_ERROR
void bme280_get_reading(bme280_reading_t *reading);