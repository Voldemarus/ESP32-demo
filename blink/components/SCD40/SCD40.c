/**
 * SCD40.c - Компонент для работы с датчиком CO2 SCD40
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 */

#include "SCD40.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include <string.h>
#include <math.h>

static const char *TAG = "SCD40";

// ---------- I2C адрес и команды SCD4x ----------
#define SCD40_I2C_ADDR 0x62
/*
    SCD40 поддерживает только непрерывное измерение, разовый запрос данных недоступен
    время прекращения измерения составляет порядка 500 ms.
*/
#define SCD40_CMD_START_PERIODIC 0x21B1
#define SCD40_CMD_STOP_PERIODIC 0x3F86
#define SCD40_CMD_STOP_PERIODIC_TIME 500 // время остановки опроса
#define SCD40_CMD_READ_MEAS 0xEC05
#define SCD40_CMD_START_LOWPOWER_PERIODIC 0x21AC

/*
    Команды настройки компенсационных смещений параметров
*/
#define SCD40_CMD_TEMP_OFFSET_READ 0x2318
#define SCD40_CMD_TEMP_OFFSET_WRITE 0x241D
#define SCD40_CMD_ALTITUDE_READ 0x2322
#define SCD40_CMD_ALTITUDE_WRITE 0x2427
#define SCD40_CMD_PRESSURE_WRITE 0xE000

/*
    Команды калибровки сенсора
*/
#define SCD40_CMD_CALIBRATION 0x362F
#define SCD40_CMD_CALIBRATION_TIME 400 // время отработки калибровки
#define SCD40_CMD_SET_AUTOCALIBRATION_ON 0x2416
#define SCD40_CMD_GET_AUTOCALIBRATION_ON 0x2313

/*
    Сервисные команды
*/
#define SCD40_CMD_PERSIST_SETTINGS  0x3615
#define SCD40_CMD_PERSIST_SETTINGS_TIME 800
#define SCD40_CMD_GET_SERIAL 0x3682
#define SCD40_CMD_PERFORM_SELFTEST  0x3639
#define SCD40_CMD_PERFORM_SELFTEST_TIME 10000
#define SCD40_CMD_PERFORM_FACTORY_RESET 0x3632
#define SCD40_CMD_PERFORM_FACTORY_RESET_TIME    1200
#define SCD40_CMD_REINIT    0x3646
#define SCD40_CMD_REINIT_TIME   20


#define SCD40_CMD_GET_DATA_READY 0xE4B8
#define SCD40_CMD_SOFT_RESET 0x3646

// ---------- CRC-8 (Sensirion) ----------
#define SCD40_CRC_POLY 0x31
#define SCD40_CRC_INIT 0xFF

static uint8_t scd40_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = SCD40_CRC_INIT;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ SCD40_CRC_POLY;
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// ---------- Глобальные переменные ----------
static i2c_master_dev_handle_t s_dev = NULL;
static bool s_initialized = false;
static TaskHandle_t s_debug_task = NULL;
static volatile bool s_debug_stop = false;

// ---------- Низкоуровневые функции I2C ----------
static esp_err_t scd40_write_cmd(uint16_t cmd)
{
    uint8_t frame[2] = {(uint8_t)(cmd >> 8), (uint8_t)(cmd & 0xFF)};
    return i2c_master_transmit(s_dev, frame, sizeof(frame), 1000);
}

static esp_err_t scd40_read_words(uint8_t *buf, size_t word_count)
{
    // Чтение word_count 16-битных слов + CRC для каждого
    size_t len = word_count * 3; // 2 байта данных + 1 байт CRC
    esp_err_t err = i2c_master_receive(s_dev, buf, len, 1000);
    if (err != ESP_OK)
        return err;

    // Проверка CRC для каждого слова
    for (size_t i = 0; i < word_count; i++)
    {
        uint8_t *w = &buf[i * 3];
        if (scd40_crc8(w, 2) != w[2])
        {
            ESP_LOGE(TAG, "CRC error in word %d", (int)i);
            return ESP_ERR_INVALID_CRC;
        }
    }
    return ESP_OK;
}

// ---------- Внешние функции ----------
esp_err_t scd40_init(i2c_master_bus_handle_t bus_handle)
{
    if (bus_handle == NULL)
    {
        ESP_LOGE(TAG, "I2C bus handle is NULL");
        return ESP_ERR_SCD40_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SCD40_I2C_ADDR,
        .scl_speed_hz = 100000, // 100 кГц (можно 400 кГц)
    };

    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &s_dev);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(err));
        return ESP_ERR_SCD40_NOT_FOUND;
    }

    // Проверка связи: запускаем периодическое измерение
    err = scd40_write_cmd(SCD40_CMD_START_PERIODIC);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start periodic measurement: %s", esp_err_to_name(err));
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
        return ESP_ERR_SCD40_NOT_FOUND;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "SCD40 initialized successfully");
    return ESP_OK;
}

void scd40_get_reading(scd40_reading_t *reading)
{
    if (reading == NULL)
        return;

    // Инициализация выходной структуры значениями по умолчанию
    reading->valid = false;
    reading->data_ready = false;
    reading->error = ESP_OK;
    reading->co2 = 0.0f;
    reading->temperature = 0.0f;
    reading->humidity = 0.0f;

    if (!s_initialized || s_dev == NULL)
    {
        reading->error = ESP_ERR_SCD40_NOT_INITIALIZED;
        return;
    }

    // 1. Проверка готовности данных
    esp_err_t err = scd40_write_cmd(SCD40_CMD_GET_DATA_READY);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }

    uint8_t ready_buf[3]; // слово + CRC
    err = scd40_read_words(ready_buf, 1);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }

    uint16_t ready_word = ((uint16_t)ready_buf[0] << 8) | ready_buf[1];
    if ((ready_word & 0x07FF) == 0)
    { // младшие 11 бит — статус готовности
        reading->error = ESP_ERR_SCD40_FIFO_EMPTY;
        return;
    }
    reading->data_ready = true;

    // 2. Чтение измерения (3 слова: CO2, T, RH)
    err = scd40_write_cmd(SCD40_CMD_READ_MEAS);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }

    uint8_t meas_buf[9]; // 3 слова * (2 байта + CRC)
    err = scd40_read_words(meas_buf, 3);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }

    // 3. Преобразование сырых значений
    uint16_t raw_co2 = ((uint16_t)meas_buf[0] << 8) | meas_buf[1];
    uint16_t raw_t = ((uint16_t)meas_buf[3] << 8) | meas_buf[4];
    uint16_t raw_rh = ((uint16_t)meas_buf[6] << 8) | meas_buf[7];

    reading->co2 = (float)raw_co2;
    reading->temperature = -45.0f + 175.0f * ((float)raw_t / 65536.0f);
    reading->humidity = 100.0f * ((float)raw_rh / 65536.0f);

    reading->valid = true;
    reading->error = ESP_OK;
}

// ---------- Отладочная задача ----------
static void scd40_debug_task(void *arg)
{
    uint32_t delay_ms = (uint32_t)arg;
    scd40_reading_t reading;

    while (!s_debug_stop)
    {
        scd40_get_reading(&reading);
        if (reading.valid)
        {
            ESP_LOGI(TAG, "CO2=%.0f ppm, T=%.2f °C, RH=%.2f %%",
                     reading.co2, reading.temperature, reading.humidity);
        }
        else
        {
            ESP_LOGD(TAG, "No valid data (error=0x%x)", reading.error);
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }

    s_debug_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t scd40_start_ppg_debug(uint32_t sample_rate_hz)
{
    if (!s_initialized)
    {
        return ESP_ERR_SCD40_NOT_INITIALIZED;
    }
    if (s_debug_task != NULL)
    {
        return ESP_OK; // уже запущено
    }
    if (sample_rate_hz == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t delay_ms = 1000 / sample_rate_hz;
    if (delay_ms < 1)
        delay_ms = 1;

    s_debug_stop = false;
    BaseType_t ret = xTaskCreate(scd40_debug_task, "scd40_debug", 4096,
                                 (void *)delay_ms, 5, &s_debug_task);
    if (ret != pdPASS)
    {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t scd40_stop_ppg_debug(void)
{
    if (s_debug_task == NULL)
    {
        return ESP_OK;
    }
    s_debug_stop = true;
    // Даём задаче время завершиться
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}