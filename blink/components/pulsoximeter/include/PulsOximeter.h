/**
 * PulsOximeter.h - заголовочный файл для работы с пуольсоксиметром
 *                  GY-MAX30102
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
#define ESP_ERR_PULSOX_NOT_FOUND (ESP_ERR_INVALID_STATE)         // сенсор не отвечает / неверный PART_ID
#define ESP_ERR_PULSOX_FIFO_EMPTY (ESP_ERR_NOT_FOUND)            // в FIFO пока нет данных
#define ESP_ERR_PULSOX_NOT_INITIALIZED (ESP_ERR_INVALID_STATE)   // init() не вызывался
#define ESP_ERR_PULSOX_SIGNAL_INVALID (ESP_ERR_INVALID_RESPONSE) // AC-компонента слишком мала (нет пальца)

// Пин для сигнала INT пульсоксиметра, применяется для получения данных
// по готовности устройства
#define PULSOXIMETER_INT 27 //  16 для ESP32-S3

typedef struct
{
    bool valid;           // true, если SpO2 рассчитан корректно
    bool hr_valid;        // true, если пульс (BPM) рассчитан корректно
    esp_err_t error;      // ESP_OK или причина, если ни SpO2, ни BPM не получены
    float oxygen;         // SpO2, % (0, если не рассчитан)
    float heart_rate;     // пульс, BPM (0, если не рассчитан)
    int64_t timestamp_us; // метка времени последнего образца
} pulseoximeter_reading_t;

// Возвращает ESP_OK при обнаружении MAX30102, иначе — ESP_ERR_PULSOX_NOT_FOUND
esp_err_t pulsoximeter_init(i2c_master_bus_handle_t bus_handle);

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_PULSOX_FIFO_EMPTY
void pulsoximeter_get_reading(pulseoximeter_reading_t *reading);

/* Включает/выключает вывод сырых IR-отсчётов в лог (для отладки PPG).
 * Запускает отдельную задачу с частотой дискретизации датчика. */
esp_err_t pulsoximeter_start_ppg_debug(uint32_t sample_rate_hz);
esp_err_t pulsoximeter_stop_ppg_debug(void);

// включение/выключение датчика
esp_err_t pulsoximeter_onoff(bool on);

/* --- Управление питанием (SHDN bit) --- */
esp_err_t pulsoximeter_wake(void);    /* выход из shutdown, PROX_INT готов */
esp_err_t pulsoximeter_sleep(void);   /* вход в shutdown (0.7 мкА) */
bool      pulsoximeter_is_sleeping(void);

/* --- Детекция пальца через INT (PROX_INT) --- */
/* Блокирующее ожидание: 0 = ждать вечно, иначе таймаут в мс.
 * Если палец УЖЕ на датчике — возвращается сразу. */
esp_err_t pulsoximeter_wait_for_finger(uint32_t timeout_ms);
bool      pulsoximeter_finger_present(void);