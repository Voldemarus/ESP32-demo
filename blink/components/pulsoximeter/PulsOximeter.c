/**
 * PulsOximeter.с -  Компонент для работы с пуольсоксиметром
 *                  GY-MAX30102
 *
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 */

#include "PulsOximeter.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

// ---- Регистры MAX30102 ----
#define MAX30102_ADDR 0x57
#define REG_FIFO_WR_PTR 0x04
#define REG_OVF_COUNTER 0x05
#define REG_FIFO_RD_PTR 0x06
#define REG_FIFO_DATA 0x07
#define REG_FIFO_CONFIG 0x08
#define REG_MODE_CONFIG 0x09
#define REG_SPO2_CONFIG 0x0A
#define REG_LED1_PA 0x0C
#define REG_LED2_PA 0x0D
#define REG_PART_ID 0xFF
#define MAX30102_PART_ID 0x15

// ---- Параметры алгоритма расчета насыщаемости кислородом ----
#define SAMPLE_RATE_HZ 100
#define SAMPLE_PERIOD_US (1000000LL / SAMPLE_RATE_HZ) // 10000 us
#define PULSE_WIN 256                                 // ~2.5 сек при 100 Гц (для DC и пиков)
#define SPO2_WIN 100                                  // 1 сек при 100 Гц (для AC/DC)
#define MIN_AC_AMPLITUDE 50                           // порог «палец приложен» (18-бит АЦП)
#define PEAK_MIN_INTERVAL_US 300000LL                 // 200 BPM
#define PEAK_MAX_INTERVAL_US 2000000LL                // 30 BPM
#define MAX_PEAKS 8

typedef struct
{
    uint32_t red;
    uint32_t ir;
    int64_t ts;
} pulse_sample_t;

static const char *TAG = "GY-MAX30102";
static i2c_master_dev_handle_t s_dev = NULL;

static pulse_sample_t s_samples[PULSE_WIN];
static int s_idx = 0;   // следующая позиция записи
static int s_count = 0; // реальное число образцов (<= PULSE_WIN)

static int64_t s_peak_ts[MAX_PEAKS]; // метки времени принятых пиков
static int s_peak_count = 0;
static int64_t s_last_peak_ts = 0;

// ---------- Низкоуровневый I2C ----------

static esp_err_t max30102_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

static esp_err_t max30102_read_reg(uint8_t reg, uint8_t *out)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, 1, 100);
}

static esp_err_t max30102_read_fifo_sample(uint32_t *red, uint32_t *ir)
{
    uint8_t reg = REG_FIFO_DATA;
    uint8_t buf[6];
    esp_err_t err = i2c_master_transmit_receive(s_dev, &reg, 1, buf, 6, 100);
    if (err != ESP_OK)
        return err;

    *red = ((uint32_t)(buf[0] & 0x03) << 16) | ((uint32_t)buf[1] << 8) | buf[2];
    *ir = ((uint32_t)(buf[3] & 0x03) << 16) | ((uint32_t)buf[4] << 8) | buf[5];
    return ESP_OK;
}

// ---------- Сброс состояния алгоритма ----------

static void reset_state(void)
{
    s_idx = 0;
    s_count = 0;
    s_peak_count = 0;
    s_last_peak_ts = 0;
    memset(s_samples, 0, sizeof(s_samples));
    memset(s_peak_ts, 0, sizeof(s_peak_ts));
}

// ---------- Инициализация ----------

esp_err_t pulsoximeter_init(i2c_master_bus_handle_t bus_handle)
{
    ESP_LOGI(TAG, ">>> pulsoximeter_init started!");
    if (bus_handle == NULL)
        return ESP_ERR_INVALID_ARG;

    // 1) Добавить устройство на шину
    if (s_dev == NULL)
    {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MAX30102_ADDR,
            .scl_speed_hz = 100000, // стандартная скорость - 100 KHz
        };
        esp_err_t err = i2c_master_bus_add_device(bus_handle, &cfg, &s_dev);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "add_device: %s", esp_err_to_name(err));
            return err;
        }
    }
    ESP_LOGI(TAG, ">>> pulsoximeter_init found on bus!");

    // 2) Проверка PART_ID
    uint8_t part_id = 0;
    if (max30102_read_reg(REG_PART_ID, &part_id) != ESP_OK)
    {
        ESP_LOGE(TAG, "no ACK from 0x%02X", MAX30102_ADDR);
        return ESP_ERR_PULSOX_NOT_FOUND;
    }
    if (part_id != MAX30102_PART_ID)
    {
        ESP_LOGE(TAG, "wrong PART_ID 0x%02X", part_id);
        return ESP_ERR_PULSOX_NOT_FOUND;
    }
    ESP_LOGI(TAG, ">>> pulsoximeter_PartID found and checked!");

    // 3) Software reset и ожидание готовности
    if (max30102_write_reg(REG_MODE_CONFIG, 0x40) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    for (int i = 0; i < 50; i++)
    {
        uint8_t mode = 0xFF;
        if (max30102_read_reg(REG_MODE_CONFIG, &mode) == ESP_OK && !(mode & 0x40))
            break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    ESP_LOGI(TAG, ">>> pulsoximeterreset passed!");

    // 4) FIFO: 4-sample averaging, rollover enabled
    if (max30102_write_reg(REG_FIFO_CONFIG, 0x50) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    ESP_LOGI(TAG, ">>> pulsoximeterrollover enambled!");

    // 5) SpO2 config: ADC 4096nA, 100 Hz, 411 us (18 bit)
    if (max30102_write_reg(REG_SPO2_CONFIG, (1 << 5) | (1 << 2) | 0x03) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    ESP_LOGI(TAG, ">>> pulsoximeterADC configured!");

    // 6) LED current ~7 mA
    if (max30102_write_reg(REG_LED1_PA, 0x24) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    if (max30102_write_reg(REG_LED2_PA, 0x24) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    ESP_LOGI(TAG, ">>> pulsoximeter LED current set!");

    // 7) SpO2 mode (RED + IR) и очистка FIFO
    if (max30102_write_reg(REG_MODE_CONFIG, 0x03) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
    max30102_write_reg(REG_OVF_COUNTER, 0x00);
    max30102_write_reg(REG_FIFO_RD_PTR, 0x00);

    ESP_LOGI(TAG, ">>> pulsoximeter configuration set!");

    reset_state();
    ESP_LOGI(TAG, "MAX30102 initialized (PART_ID=0x%02X)", part_id);
    return ESP_OK;
}

// ---------- Детектор пиков (пульс) ----------

static uint32_t get_ir_at(int back) // back=0 → самый свежий
{
    int idx = (s_idx - 1 - back + 2 * PULSE_WIN) % PULSE_WIN;
    return s_samples[idx].ir;
}

static int64_t get_ts_at(int back)
{
    int idx = (s_idx - 1 - back + 2 * PULSE_WIN) % PULSE_WIN;
    return s_samples[idx].ts;
}

static void detect_peak(void)
{
    if (s_count < 3)
        return;

    uint32_t cur = get_ir_at(1); // предпоследний
    uint32_t prev = get_ir_at(2);
    uint32_t next = get_ir_at(0); // только что пришедший
    int64_t ts = get_ts_at(1);

    // 1) Локальный максимум
    if (!(cur > prev && cur > next))
        return;

    // 2) Пик должен быть выше DC + порог
    uint64_t sum = 0;
    for (int i = 0; i < s_count; i++)
        sum += s_samples[i].ir;
    float dc = (float)sum / s_count;
    if (cur < dc + MIN_AC_AMPLITUDE)
        return;

    // 3) Отсечка слишком частых/пропущенных пиков
    if (s_last_peak_ts > 0)
    {
        int64_t dt = ts - s_last_peak_ts;
        if (dt < PEAK_MIN_INTERVAL_US)
            return; // дребезг
        if (dt > PEAK_MAX_INTERVAL_US)
            s_peak_count = 0; // потеряли серию
    }

    s_last_peak_ts = ts;

    if (s_peak_count < MAX_PEAKS)
    {
        s_peak_ts[s_peak_count++] = ts;
    }
    else
    {
        memmove(&s_peak_ts[0], &s_peak_ts[1], (MAX_PEAKS - 1) * sizeof(int64_t));
        s_peak_ts[MAX_PEAKS - 1] = ts;
    }
}

// ---------- Расчёт BPM ----------

static bool calc_heart_rate(float *bpm_out)
{
    if (s_peak_count < 2)
        return false;

    int64_t total = 0;
    int valid = 0;
    for (int i = 1; i < s_peak_count; i++)
    {
        int64_t dt = s_peak_ts[i] - s_peak_ts[i - 1];
        if (dt >= PEAK_MIN_INTERVAL_US && dt <= PEAK_MAX_INTERVAL_US)
        {
            total += dt;
            valid++;
        }
    }
    if (valid == 0)
        return false;

    float avg_us = (float)total / valid;
    *bpm_out = 60.0f * 1000000.0f / avg_us;
    return true;
}

// ---------- Расчёт SpO2 ----------

static bool calc_spo2(float *spo2_out)
{
    if (s_count < SPO2_WIN)
        return false;

    uint64_t sum_r = 0, sum_i = 0;
    for (int k = 0; k < SPO2_WIN; k++)
    {
        int idx = (s_idx - SPO2_WIN + k + PULSE_WIN) % PULSE_WIN;
        sum_r += s_samples[idx].red;
        sum_i += s_samples[idx].ir;
    }
    float dc_r = (float)sum_r / SPO2_WIN;
    float dc_i = (float)sum_i / SPO2_WIN;

    float ac_r_sq = 0, ac_i_sq = 0;
    for (int k = 0; k < SPO2_WIN; k++)
    {
        int idx = (s_idx - SPO2_WIN + k + PULSE_WIN) % PULSE_WIN;
        float dr = s_samples[idx].red - dc_r;
        float di = s_samples[idx].ir - dc_i;
        ac_r_sq += dr * dr;
        ac_i_sq += di * di;
    }
    float ac_r = sqrtf(ac_r_sq / SPO2_WIN);
    float ac_i = sqrtf(ac_i_sq / SPO2_WIN);

    if (dc_r < 1.0f || dc_i < 1.0f)
        return false;
    if (ac_r < MIN_AC_AMPLITUDE || ac_i < MIN_AC_AMPLITUDE)
        return false;

    // Ratio-of-ratios
    float R = (ac_r / dc_r) / (ac_i / dc_i);
    float s = -45.060f * R * R + 30.354f * R + 94.845f;
    if (s > 100.0f)
        s = 100.0f;
    if (s < 70.0f)
        s = 70.0f;
    *spo2_out = s;
    return true;
}

// ---------- Публичное чтение ----------

void pulsoximeter_get_reading(pulseoximeter_reading_t *reading)
{
    if (reading == NULL)
        return;

    reading->valid = false;
    reading->hr_valid = false;
    reading->oxygen = 0.0f;
    reading->heart_rate = 0.0f;
    reading->timestamp_us = 0;

    if (s_dev == NULL)
    {
        reading->error = ESP_ERR_PULSOX_NOT_INITIALIZED;
        return;
    }

    // 1) Сколько образцов готово в FIFO
    uint8_t wr = 0, rd = 0;
    esp_err_t err = max30102_read_reg(REG_FIFO_WR_PTR, &wr);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }
    err = max30102_read_reg(REG_FIFO_RD_PTR, &rd);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }

    int available = (int)((wr - rd + 32) % 32);
    if (available == 0)
    {
        reading->error = ESP_ERR_PULSOX_FIFO_EMPTY;
        return;
    }

    // 2) Читаем все доступные образцы, ставим каждому метку времени
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < available; i++)
    {
        uint32_t red = 0, ir = 0;
        err = max30102_read_fifo_sample(&red, &ir);
        if (err != ESP_OK)
        {
            reading->error = err;
            return;
        }

        // Старшему образцу соответствует (available-1-i) шагов назад
        int64_t sample_ts = now - (int64_t)(available - 1 - i) * SAMPLE_PERIOD_US;

        s_samples[s_idx].red = red;
        s_samples[s_idx].ir = ir;
        s_samples[s_idx].ts = sample_ts;

        s_idx = (s_idx + 1) % PULSE_WIN;
        if (s_count < PULSE_WIN)
            s_count++;

        detect_peak();
    }

    reading->timestamp_us = now;

    // 3) Расчёт метрик
    float spo2 = 0, bpm = 0;
    if (calc_spo2(&spo2))
    {
        reading->valid = true;
        reading->oxygen = spo2;
    }
    if (calc_heart_rate(&bpm))
    {
        reading->hr_valid = true;
        reading->heart_rate = bpm;
    }

    if (reading->valid || reading->hr_valid)
    {
        reading->error = ESP_OK;
    }
    else
    {
        reading->error = ESP_ERR_PULSOX_SIGNAL_INVALID;
    }
}