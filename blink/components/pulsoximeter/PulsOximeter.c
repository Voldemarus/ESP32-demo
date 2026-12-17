/**
 * PulsOximeter.c - Компонент для работы с пульсоксиметром GY-MAX30102
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 * Исправленная версия: детекция пальца, сброс «залипшего» BPM, debug PPG.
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

// ---- Параметры алгоритма ----
#define SAMPLE_RATE_HZ 25 // SETTLE_SAMPLES :: 33 Hz -> 150, 25 Hz -> 115
#define SAMPLE_PERIOD_US (1000000LL / SAMPLE_RATE_HZ)
#define PULSE_WIN 256
#define SPO2_WIN 200
#define MIN_AC_AMPLITUDE 50
#define MIN_AC_AMPLITUDE_FRAC 0.15f
#define PEAK_MIN_INTERVAL_US 500000LL
#define PEAK_MAX_INTERVAL_US 2000000LL
#define MAX_PEAKS 8
#define SPO2_MEDIAN_N 3
#define SETTLE_SAMPLES 115 /* ~4.5 с при 25 Гц: переждать полный «звон» BPF           \
                            * после ступеньки IR 680 → 122 000. С 90 (2.7 с)                   \
                            * пики 12–30k ещё на спаде транзиента — детектор \
                            * ловит шумовые вершины как пульс. */

// ---- Детектирование пальца и таймаут BPM ----
#define FINGER_MIN_IR_DC 30000 /* FIX: 50000 было слишком высоко — пульсовая          \
                                * волна иногда опускала IR до 47 000 → ложное        \
                                * «Finger removed», сброс фильтра и settle.                        \
                                * 30000 — надёжно отделяет «нет пальца» (~700–2000) \
                                * от «палец на датчике» (50 000–125 000). */
#define BPM_TIMEOUT_US (5 * 1000 * 1000)

// ---- Отладочный вывод PPG (выключить в production!) ----
#define MAX30102_DEBUG 1

typedef struct
{
    uint32_t red;
    uint32_t ir;
    int64_t ts;
    float ir_filt; // отфильтрованный IR для detect_peak
} pulse_sample_t;

static const char *TAG = "GY-MAX30102";
static i2c_master_dev_handle_t s_dev = NULL;

static pulse_sample_t s_samples[PULSE_WIN];
static int s_idx = 0;
static int s_count = 0;

static int64_t s_peak_ts[MAX_PEAKS];
static int s_peak_count = 0;
static int64_t s_last_peak_ts = 0;

/* Переменные для статичтической обработки SPO2 */
static float s_hist[SPO2_MEDIAN_N];
static int s_hist_idx = 0;
static int s_hist_count = 0;

/* Кэш последнего сырого отсчёта — используется get_raw_ir */
static volatile uint32_t s_last_raw_red = 0;
static volatile uint32_t s_last_raw_ir = 0;
static volatile int64_t s_last_raw_ir_us = 0;

/* флаги инициализации и состояние пальца */
static bool s_pulsox_initialized = false;
static bool s_finger_present = false;

/* Счётчик «успокоения» после надевания пальца.
 * Инкрементируется на каждом сэмпле, пока палец на датчике.
 * detect_peak() вызывается только когда счётчик > SETTLE_SAMPLES —
 * это позволяет переждать переходной процесс BPF. */
static int s_settle_count = 0;

/* ---------- IIR-биквад полосового фильтра ----------
 * RBJ cookbook BandPass: центральная частота fc, добротность Q.
 * Коэффициенты считаются один раз при init. */
typedef struct
{
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} biquad_t;

static void bpf_init(biquad_t *f, float fc, float Q, float fs)
{
    float w0 = 2.0f * 3.14159265f * fc / fs;
    float alpha = sinf(w0) / (2.0f * Q);
    float a0 = 1.0f + alpha;

    f->b0 = alpha / a0;
    f->b1 = 0.0f;
    f->b2 = -alpha / a0;
    f->a1 = -2.0f * cosf(w0) / a0;
    f->a2 = (1.0f - alpha) / a0;

    f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

static float biquad_step(biquad_t *f, float x)
{
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

static biquad_t s_bp_ir;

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

    uint32_t r = ((uint32_t)(buf[0] & 0x03) << 16) | ((uint32_t)buf[1] << 8) | buf[2];
    uint32_t i = ((uint32_t)(buf[3] & 0x03) << 16) | ((uint32_t)buf[4] << 8) | buf[5];

    s_last_raw_red = r;
    s_last_raw_ir = i;
    s_last_raw_ir_us = esp_timer_get_time();

#ifdef MAX30102_DEBUG
    printf("PPG,%lu,%lu\n", (unsigned long)r, (unsigned long)i);
#endif

    if (red)
        *red = r;
    if (ir)
        *ir = i;
    return ESP_OK;
}

// ---------- Сброс состояния ----------

static void reset_state(void)
{
    s_idx = 0;
    s_count = 0;
    s_peak_count = 0;
    s_last_peak_ts = 0;
    s_settle_count = 0;
    memset(s_samples, 0, sizeof(s_samples));
    memset(s_peak_ts, 0, sizeof(s_peak_ts));
    // очистка регистров SPO2
    s_hist_idx = 0;
    s_hist_count = 0;
    // очищать кольцевой массив не нужно, поскольку
    // все определяется индексом и счетчиком
}

// ----------- Перевод в спящее состояние и побудка ----------

esp_err_t pulsoximeter_onoff(bool on)
{
    uint8_t config;
    esp_err_t error = max30102_read_reg(REG_MODE_CONFIG, &config);
    if (error != ESP_OK)
    {
        return error;
    }
    // при установке старщего бита датчик переходит в спящий режим, при
    // сбросе - возвращается в активное состояние
    config = (on ? (config & 0x7F) : (config | 0x80));
    error = max30102_write_reg(REG_MODE_CONFIG, config);
    return error;
}

// ---------- Инициализация ----------

esp_err_t pulsoximeter_init(i2c_master_bus_handle_t bus_handle)
{
    if (bus_handle == NULL)
        return ESP_ERR_INVALID_ARG;

    if (s_dev == NULL)
    {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MAX30102_ADDR,
            .scl_speed_hz = 100000,
        };
        esp_err_t err = i2c_master_bus_add_device(bus_handle, &cfg, &s_dev);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "add_device: %s", esp_err_to_name(err));
            return err;
        }
    }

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
    if (max30102_write_reg(REG_MODE_CONFIG, 0x40) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    for (int i = 0; i < 50; i++)
    {
        uint8_t mode = 0xFF;
        if (max30102_read_reg(REG_MODE_CONFIG, &mode) == ESP_OK && !(mode & 0x40))
            break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (max30102_write_reg(REG_FIFO_CONFIG, 0x50) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    if (max30102_write_reg(REG_SPO2_CONFIG, (1 << 5) | (1 << 2) | 0x03) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    if (max30102_write_reg(REG_LED1_PA, 0x24) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    if (max30102_write_reg(REG_LED2_PA, 0x24) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    if (max30102_write_reg(REG_MODE_CONFIG, 0x03) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
    max30102_write_reg(REG_OVF_COUNTER, 0x00);
    max30102_write_reg(REG_FIFO_RD_PTR, 0x00);

    reset_state();
    s_finger_present = false;
    s_pulsox_initialized = true;

    bpf_init(&s_bp_ir, 1.5f, 1.0f, (float)SAMPLE_RATE_HZ);

    ESP_LOGI(TAG, "MAX30102 initialized (PART_ID=0x%02X)", part_id);
    return ESP_OK;
}

// ---------- Debug API: сырой отсчёт ----------

esp_err_t pulsoximeter_get_raw_ir(uint32_t *ir_raw)
{
    if (ir_raw == NULL)
        return ESP_ERR_INVALID_ARG;
    if (!s_pulsox_initialized)
        return ESP_ERR_INVALID_STATE;

    uint32_t v = s_last_raw_ir;
    int64_t t = s_last_raw_ir_us;

    if (t == 0)
        return ESP_ERR_NOT_FINISHED;

    if ((esp_timer_get_time() - t) > 200000)
        return ESP_ERR_INVALID_STATE;

    *ir_raw = v;
    return ESP_OK;
}

// ---------- Доступ к буферу ----------

static float get_ir_filt_at(int back)
{
    int idx = (s_idx - 1 - back + 2 * PULSE_WIN) % PULSE_WIN;
    return s_samples[idx].ir_filt;
}

static int64_t get_ts_at(int back)
{
    int idx = (s_idx - 1 - back + 2 * PULSE_WIN) % PULSE_WIN;
    return s_samples[idx].ts;
}

// ---------- Детектор пиков ----------

static void detect_peak(void)
{
    if (s_count < 10)
        return;

    float cur = get_ir_filt_at(1);
    float prev = get_ir_filt_at(2);
    float next = get_ir_filt_at(0);
    int64_t ts = get_ts_at(1);

    /* 1) Локальный максимум */
    if (!(cur > prev && cur > next))
        return;

    /* 2) Порог по последним 50 сэмплам (не по всему буферу) */
    float mn = 0, mx = 0;
    int win = (s_count < 50) ? s_count : 50;
    for (int k = 0; k < win; k++)
    {
        float v = get_ir_filt_at(k);
        if (v < mn)
            mn = v;
        if (v > mx)
            mx = v;
    }
    float ac_amp = mx - mn;
    if (ac_amp < 100.0f)
        return;
    if (cur < MIN_AC_AMPLITUDE_FRAC * ac_amp)
        return;

    /* 3) Отсечка слишком частых/пропущенных пиков */
    if (s_last_peak_ts > 0)
    {
        int64_t dt = ts - s_last_peak_ts;
        if (dt < PEAK_MIN_INTERVAL_US)
            return;
        if (dt > PEAK_MAX_INTERVAL_US)
            s_peak_count = 0;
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

// ---------- BPM ----------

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

// ---------- SpO2 ----------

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

    float R = (ac_r / dc_r) / (ac_i / dc_i);
    float s = -45.060f * R * R + 30.354f * R + 94.845f;
    if (R < 0.4f || R > 0.9f)
        return false;
    if (s > 100.0f)
        s = 100.0f;
    if (s < 70.0f)
        return false;

    s_hist[s_hist_idx] = s;
    s_hist_idx = (s_hist_idx + 1) % SPO2_MEDIAN_N;
    if (s_hist_count < SPO2_MEDIAN_N)
        s_hist_count++;

    float tmp[SPO2_MEDIAN_N];
    memcpy(tmp, s_hist, sizeof(tmp));
    for (int i = 0; i < s_hist_count; i++)
        for (int j = i + 1; j < s_hist_count; j++)
            if (tmp[j] < tmp[i])
            {
                float t = tmp[i];
                tmp[i] = tmp[j];
                tmp[j] = t;
            }

    *spo2_out = tmp[s_hist_count / 2];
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
    reading->error = ESP_OK;

    if (s_dev == NULL)
    {
        reading->error = ESP_ERR_PULSOX_NOT_INITIALIZED;
        return;
    }

    /* FIX: при ROLLOVER_EN=1 (FIFO_CONFIG=0x50) возможна ситуация
     * wr == rd, но буфер полон (32 сэмпла). Регистр OVF_COUNTER
     * различает «пусто» и «переполнено» — при ovf>0 указатели
     * сравнялись именно из-за перезаписи. */
    uint8_t wr = 0, rd = 0, ovf = 0;
    esp_err_t err = max30102_read_reg(REG_FIFO_WR_PTR, &wr);
    if (err != ESP_OK)
    {
        reading->error = err;
        return;
    }
    err = max30102_read_reg(REG_OVF_COUNTER, &ovf);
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

    /* overflow → часть сэмплов потеряна, метки времени недостоверны,
     * состояние BPF устарело. Делаем soft-reset FIFO и фильтра.
     * ВАЖНО: s_finger_present НЕ трогаем — палец мог остаться на датчике,
     * иначе следующий сэмпл залогирует ложное «Finger detected». */
    if (ovf > 0)
    {
        /* FIX: сбрасываем указатели FIFO, пока устройство в standby (MODE=010).
         * В активном SpO2 (MODE=011) запись в WR_PTR может игнорироваться или
         * применяться частично → WR_PTR остаётся на старом значении, новые
         * сэмплы сразу переполняют FIFO, и overflow повторяется каждый вызов. */
        max30102_write_reg(REG_MODE_CONFIG, 0x02); /* Standby */
        vTaskDelay(pdMS_TO_TICKS(2));              /* дать датчику "успокоиться" */

        max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
        max30102_write_reg(REG_OVF_COUNTER, 0x00);
        max30102_write_reg(REG_FIFO_RD_PTR, 0x00);

        max30102_write_reg(REG_MODE_CONFIG, 0x03); /* назад в SpO2 */

        reset_state();
        s_bp_ir.x1 = s_bp_ir.x2 = s_bp_ir.y1 = s_bp_ir.y2 = 0.0f;
        reading->error = ESP_ERR_PULSOX_FIFO_EMPTY;
        return;
    }

    int available = (int)((wr - rd + 32) % 32);
    if (available == 0)
    {
        reading->error = ESP_ERR_PULSOX_FIFO_EMPTY;
        return;
    }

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

        int64_t sample_ts = now - (int64_t)(available - 1 - i) * SAMPLE_PERIOD_US;

        bool sample_finger = (ir >= FINGER_MIN_IR_DC);
        if (sample_finger != s_finger_present)
        {
            ESP_LOGI(TAG, "Finger %s (IR=%lu)",
                     sample_finger ? "detected" : "removed",
                     (unsigned long)ir);
            s_finger_present = sample_finger;
            reset_state();
            s_bp_ir.x1 = s_bp_ir.x2 = s_bp_ir.y1 = s_bp_ir.y2 = 0.0f;
            s_settle_count = 0;
        }

        s_samples[s_idx].red = red;
        s_samples[s_idx].ir = ir;
        s_samples[s_idx].ir_filt = biquad_step(&s_bp_ir, (float)ir);
        s_samples[s_idx].ts = sample_ts;
        s_idx = (s_idx + 1) % PULSE_WIN;
        if (s_count < PULSE_WIN)
            s_count++;

#ifdef MAX30102_DEBUG
        printf("PPG_F,%ld\n",
               (long)(s_samples[(s_idx - 1 + PULSE_WIN) % PULSE_WIN].ir_filt * 100));
#endif

        if (sample_finger)
        {
            s_settle_count++;
            if (s_settle_count > SETTLE_SAMPLES)
                detect_peak();
        }
    }
    reading->timestamp_us = now;

    if (!s_finger_present)
    {
        reading->error = ESP_ERR_PULSOX_SIGNAL_INVALID;
        return;
    }

    if (s_last_peak_ts > 0 &&
        (esp_timer_get_time() - s_last_peak_ts) > BPM_TIMEOUT_US)
    {
        s_peak_count = 0;
        s_last_peak_ts = 0;
    }

    float spo2 = 0, bpm = 0;

    if (s_settle_count > SETTLE_SAMPLES && calc_spo2(&spo2))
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
        reading->error = ESP_OK;
    else
        reading->error = ESP_ERR_PULSOX_SIGNAL_INVALID;
}