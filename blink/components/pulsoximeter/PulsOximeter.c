/**
 * PulsOximeter.c - Компонент для работы с пульсоксиметром GY-MAX30102
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 * С поддержкой shutdown (power saving).
 *
 * кристалл 30102 НЕ поддеривает PROX_INT, для этого требуется 30105, поэтому
 * используем поллинг.
 */

#include "PulsOximeter.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include <string.h>
#include <math.h>

// ---- Регистры MAX30102 ----
#define MAX30102_ADDR 0x57
#define REG_INTR_STATUS_1 0x00
#define REG_INTR_STATUS_2 0x01
#define REG_INTR_ENABLE_1 0x02
#define REG_INTR_ENABLE_2 0x03
#define REG_FIFO_WR_PTR 0x04
#define REG_OVF_COUNTER 0x05
#define REG_FIFO_RD_PTR 0x06
#define REG_FIFO_DATA 0x07
#define REG_FIFO_CONFIG 0x08
#define REG_MODE_CONFIG 0x09
#define REG_SPO2_CONFIG 0x0A
#define REG_LED1_PA 0x0C
#define REG_LED2_PA 0x0D
#define REG_PROX_INT_THRESH 0x30
#define REG_PART_ID 0xFF
#define MAX30102_PART_ID 0x15

#define MODE_SHDN_BIT 0x80
#define MODE_SPO2 0x03
#define INTR2_PROX_EN_BIT 0x01

// ---- Параметры алгоритма ----
#define SAMPLE_RATE_HZ 25 /* 100 Гц / SMP_AVE(4) */
#define SAMPLE_PERIOD_US (1000000LL / SAMPLE_RATE_HZ)
#define SPO2_WIN 300  /* кольцевой буфер SPO2 */
#define PULSE_WIN 512 /* кольцевой буфер пульса - должен быть больше SPO2_WIN */
#define MIN_AC_AMPLITUDE 50
#define MIN_AC_AMPLITUDE_FRAC 0.15f
#define PEAK_MIN_INTERVAL_US 500000LL
#define PEAK_MAX_INTERVAL_US 2000000LL
#define MAX_PEAKS 8
#define SPO2_MEDIAN_N 5
#define BPM_MEDIAN_N 9 /* медиана по 5 последним BPM — убирает выбросы */
#define SETTLE_SAMPLES 115
#define FINGER_MIN_IR_DC 30000
#define BPM_TIMEOUT_US (5 * 1000 * 1000)

#ifndef CONFIG_PULSOX_SPO2_DC_RATIO_MAX
#define CONFIG_PULSOX_SPO2_DC_RATIO_MAX 0.95f /* отражательный: 0.6–0.95 */
#endif
#ifndef CONFIG_PULSOX_SPO2_MIN_PI
#define CONFIG_PULSOX_SPO2_MIN_PI 0.004f /* 0.2 % — ниже нет пульсации */
#endif
#ifndef CONFIG_PULSOX_SPO2_MAX_DC_DRIFT
#define CONFIG_PULSOX_SPO2_MAX_DC_DRIFT 0.05f /* 5 % — палец не должен дёргаться */
#endif

#ifndef CONFIG_PULSOX_SPO2_AC_DROP_MAX
#define CONFIG_PULSOX_SPO2_AC_DROP_MAX 0.70f /* падение AC_I >30 % от пика — reject */
#endif

static float s_ac_i_max = 0.0f; /* пик AC_I с момента reset */

/* --- BPM stability gate (protects SpO2 from movement artifacts) --- */
#ifndef CONFIG_PULSOX_BPM_JUMP_THRESHOLD
#define CONFIG_PULSOX_BPM_JUMP_THRESHOLD 0.10f /* 10 % */
#endif
#ifndef CONFIG_PULSOX_BPM_STABLE_TIME_US
#define CONFIG_PULSOX_BPM_STABLE_TIME_US 2000000LL /* 2 с */
#endif

static float s_last_bpm_val = 0.0f;
static int64_t s_bpm_stable_since = 0;

// порог срабатывания для аналитической оценки SPO2
#ifndef CONFIG_PULSOX_SPO2_DC_RATIO_MAX
#define CONFIG_PULSOX_SPO2_DC_RATIO_MAX 0.95f
#endif

/* Порог PROX_INT: топ-8 бит 18-битного IR ADC (IR >> 10).
 * 30000 / 1024 ≈ 29. Датчик сравнивает IR[17:10] с этим байтом. */
#define PROX_THRESHOLD_BYTE ((uint8_t)(FINGER_MIN_IR_DC >> 10))

// ---- Отладочный вывод ----
#define MAX30102_DEBUG 1

typedef struct
{
    uint32_t red;
    uint32_t ir;
    int64_t ts;
    float ir_filt;
} pulse_sample_t;

static const char *TAG = "GY-MAX30102";
static i2c_master_dev_handle_t s_dev = NULL;

static pulse_sample_t s_samples[PULSE_WIN];
static int s_idx = 0;
static int s_count = 0;

static int64_t s_peak_ts[MAX_PEAKS];
static int s_peak_count = 0;
static int64_t s_last_peak_ts = 0;

// Медианный фильтр SPO2
static float s_hist[SPO2_MEDIAN_N];
static int s_hist_idx = 0;
static int s_hist_count = 0;

/* Медианный фильтр BPM — на уровне файла, чтобы reset_state() мог очистить.
 * Без него одиночные выбросы (83.3 → 93.7 → 87.0 при пропуске пика)
 * «размазываются» по среднему по 8 пикам и портят показание. */
static float s_bpm_hist[BPM_MEDIAN_N];
static int s_bpm_idx = 0;
static int s_bpm_count = 0;

static volatile uint32_t s_last_raw_red = 0;
static volatile uint32_t s_last_raw_ir = 0;
static volatile int64_t s_last_raw_ir_us = 0;

static bool s_pulsox_initialized = false;
static bool s_finger_present = false;
static bool s_pulsox_sleeping = false; /* FIX: состояние SHDN */
static int s_settle_count = 0;

/* --- INT pin (PROX_INT) --- */
static SemaphoreHandle_t s_int_sem = NULL;
static bool s_int_gpio_ready = false;

/* ---------- IIR-биквад BPF ---------- */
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

/* ---------- ISR для INT pin ---------- */
static void IRAM_ATTR pulsox_int_isr(void *arg)
{
    (void)arg;
    BaseType_t woken = pdFALSE;
    if (s_int_sem)
        xSemaphoreGiveFromISR(s_int_sem, &woken);
    if (woken)
        portYIELD_FROM_ISR();
}

static esp_err_t setup_int_gpio(void)
{
#ifdef CONFIG_PULSOXIMETER_INTERRUPT
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGW(TAG, "gpio_install_isr_service: %s", esp_err_to_name(err));
    }
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << CONFIG_PULSOXIMETER_INTERRUPT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, /* INT — open-drain, active-low */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    err = gpio_config(&io);
    if (err != ESP_OK)
        return err;

    err = gpio_isr_handler_add(CONFIG_PULSOXIMETER_INTERRUPT, pulsox_int_isr, NULL);
    if (err != ESP_OK)
        return err;

    s_int_gpio_ready = true;
    ESP_LOGI(TAG, "INT pin GPIO%d configured", CONFIG_PULSOXIMETER_INTERRUPT);
    return ESP_OK;
#else
    ESP_LOGW(TAG, "CONFIG_PULSOXIMETER_INTERRUPT not defined — INT wake disabled");
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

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
    // if (i >= FINGER_MIN_IR_DC)
    //     printf("PPG,%lu,%lu\n", (unsigned long)r, (unsigned long)i);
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
    s_idx = s_count = s_peak_count = 0;
    s_last_peak_ts = 0;
    s_settle_count = 0;
    memset(s_samples, 0, sizeof(s_samples));
    memset(s_peak_ts, 0, sizeof(s_peak_ts));
    memset(s_hist, 0, sizeof(s_hist));
    s_hist_idx = s_hist_count = 0;
    s_bpm_idx = 0;
    s_bpm_count = 0;

    /* сбросить BPM-stability (новая сессия — новый отсчёт) */
    s_last_bpm_val = 0.0f;
    s_bpm_stable_since = 0;

    s_ac_i_max = 0.0f;
}

// ---------- Управление питанием ----------

esp_err_t pulsoximeter_wake(void)
{
    if (!s_pulsox_initialized)
        return ESP_ERR_INVALID_STATE;

    /* MAX30102 не имеет PROX_INT (это фича MAX30105).
     * Настройка INTR_ENABLE_2 bit0 / PROX_INT_THRESH была бы записью
     * в reserved-регистры — не делаем её. Детекция пальца — через polling
     * в pulsoximeter_wait_for_finger(). */

    /* Погасить старые прерывания */
    uint8_t dummy;
    max30102_read_reg(REG_INTR_STATUS_1, &dummy);
    max30102_read_reg(REG_INTR_STATUS_2, &dummy);

    /* 3) Сброс FIFO — безопасно, датчик ещё в shutdown */
    max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
    max30102_write_reg(REG_OVF_COUNTER, 0x00);
    max30102_write_reg(REG_FIFO_RD_PTR, 0x00);

    /* 4) Выход из shutdown: SHDN=0, MODE=011 (SpO2) */
    if (max30102_write_reg(REG_MODE_CONFIG, MODE_SPO2) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    reset_state();
    s_bp_ir.x1 = s_bp_ir.x2 = s_bp_ir.y1 = s_bp_ir.y2 = 0.0f;
    s_finger_present = false;
    s_pulsox_sleeping = false;
    return ESP_OK;
}

esp_err_t pulsoximeter_sleep(void)
{
    if (!s_pulsox_initialized)
        return ESP_ERR_INVALID_STATE;

    /* Отключить PROX_INT — иначе INT будет дёргать ISR впустую */
    uint8_t intr_en2;
    if (max30102_read_reg(REG_INTR_ENABLE_2, &intr_en2) == ESP_OK)
    {
        intr_en2 &= ~INTR2_PROX_EN_BIT;
        max30102_write_reg(REG_INTR_ENABLE_2, intr_en2);
    }

    /* SHDN=1, режим SpO2 сохранён (0x83) — при wake() вернём 0x03 */
    if (max30102_write_reg(REG_MODE_CONFIG, MODE_SHDN_BIT | MODE_SPO2) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    reset_state();
    s_bp_ir.x1 = s_bp_ir.x2 = s_bp_ir.y1 = s_bp_ir.y2 = 0.0f;
    s_finger_present = false;
    s_pulsox_sleeping = true;
    return ESP_OK;
}

bool pulsoximeter_is_sleeping(void) { return s_pulsox_sleeping; }
bool pulsoximeter_finger_present(void) { return s_finger_present; }

/* ---------- Проверка «палец сейчас на датчике» ----------
 * Читает FIFO целиком, возвращает true если встретился IR ≥ FINGER_MIN_IR_DC.
 * При overflow делает soft-reset FIFO (стандартная процедура), чтобы не
 * накапливать «битые» сэмплы. */
static bool verify_finger_on_consume(void)
{
    uint8_t wr, rd, ovf;
    if (max30102_read_reg(REG_FIFO_WR_PTR, &wr) != ESP_OK)
        return false;
    if (max30102_read_reg(REG_OVF_COUNTER, &ovf) != ESP_OK)
        return false;
    if (max30102_read_reg(REG_FIFO_RD_PTR, &rd) != ESP_OK)
        return false;

    /* FIX: overflow → soft reset (как в pulsoximeter_get_reading).
     * Раньше verify_finger_on_consume() при ovf>0 читал только 32 «свежих»
     * сэмпла, но WR/RD оставались «сдвинутыми» — новый overflow на
     * следующей итерации. Теперь сбрасываем явно. */
    if (ovf > 0)
    {
        ESP_LOGW(TAG, "FIFO overflow (ovf=%u) during wait, soft reset", ovf);
        max30102_write_reg(REG_MODE_CONFIG, 0x02);
        vTaskDelay(pdMS_TO_TICKS(2));
        max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
        max30102_write_reg(REG_OVF_COUNTER, 0x00);
        max30102_write_reg(REG_FIFO_RD_PTR, 0x00);
        max30102_write_reg(REG_MODE_CONFIG, MODE_SPO2);
        return false;
    }

    int avail = (int)((wr - rd + 32) % 32);
    if (avail == 0)
        return false;

    bool finger = false;
    for (int i = 0; i < avail; i++)
    {
        uint32_t red, ir;
        if (max30102_read_fifo_sample(&red, &ir) == ESP_OK && ir >= FINGER_MIN_IR_DC)
            finger = true;
    }
    return finger;
}

static void setup_measurement_state(const char *reason)
{
    reset_state();
    s_bp_ir.x1 = s_bp_ir.x2 = s_bp_ir.y1 = s_bp_ir.y2 = 0.0f;
    s_finger_present = true;
    s_settle_count = 0;
    ESP_LOGI(TAG, "Finger detected (%s) — measurement starts", reason);
}

/* ----------- Ожидание нажатия пальца -------------- */

esp_err_t pulsoximeter_wait_for_finger(uint32_t timeout_ms)
{
    if (!s_pulsox_initialized)
        return ESP_ERR_INVALID_STATE;
    if (s_pulsox_sleeping)
        return ESP_ERR_INVALID_STATE;

    /* MAX30102 не имеет PROX_INT (это фича MAX30105).
     * Детекция пальца — polling каждые 100 мс по IR из FIFO.
     * Это заодно исключает FIFO overflow при длительном ожидании. */

    int64_t start = esp_timer_get_time();
    int64_t timeout_us = (int64_t)timeout_ms * 1000; /* 0 = ждать вечно */

    /* Дренаж остатков FIFO, накопленных между wake() и первым poll */
    verify_finger_on_consume();

    while (1)
    {
        /* 1) 100 мс → FIFO накопит 2–3 сэмпла (25 Гц × 0.1 с) */
        vTaskDelay(pdMS_TO_TICKS(100));

        /* 2) Дренируем FIFO и проверяем IR ≥ порога */
        bool finger = verify_finger_on_consume();

        if (finger)
        {
            setup_measurement_state("polling");
            return ESP_OK;
        }

        /* 3) Таймаут */
        if (timeout_ms != 0 && (esp_timer_get_time() - start) > timeout_us)
            return ESP_ERR_TIMEOUT;
    }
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
            .scl_speed_hz = 400000, /* Fast Mode */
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
    // уровень сигнала красного диода
    if (max30102_write_reg(REG_LED1_PA, 0x30) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;
    // уровень сигнала инфракрасного диода
    if (max30102_write_reg(REG_LED2_PA, 0x30) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    /* ВАЖНО: оставляем датчик в SpO2 mode (0x03) для обратной совместимости.
     * Для экономии — вызовите pulsoximeter_sleep() после init. */
    if (max30102_write_reg(REG_MODE_CONFIG, MODE_SPO2) != ESP_OK)
        return ESP_ERR_PULSOX_NOT_FOUND;

    max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
    max30102_write_reg(REG_OVF_COUNTER, 0x00);
    max30102_write_reg(REG_FIFO_RD_PTR, 0x00);

    /* Создать семафор для ISR */
    if (s_int_sem == NULL)
    {
        s_int_sem = xSemaphoreCreateBinary();
        if (s_int_sem == NULL)
        {
            ESP_LOGE(TAG, "failed to create INT semaphore");
            return ESP_ERR_NO_MEM;
        }
    }

    /* GPIO/ISR — опционально; если пина нет, работаем по-старому */
    setup_int_gpio();

    reset_state();
    s_finger_present = false;
    s_pulsox_sleeping = false; /* init = «проснувшийся» датчик */
    s_pulsox_initialized = true;

    bpf_init(&s_bp_ir, 1.5f, 1.0f, (float)SAMPLE_RATE_HZ);

    ESP_LOGI(TAG, "MAX30102 initialized (PART_ID=0x%02X, INT=%s)",
             part_id, s_int_gpio_ready ? "on" : "off");
    return ESP_OK;
}

// ---------- Debug API ----------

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

    if (!(cur > prev && cur > next))
        return;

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
    float bpm_raw = 60.0f * 1000000.0f / avg_us;

    /* FIX: медиана по 3 последним BPM — убирает одиночные выбросы.
     * Пример из ppg4: 83.3 → 93.7 → 87.0 (пропуск пика → +10 BPM).
     * После медианы: 83.3 → 83.3 → 87.0 (выброс не проходит). */
    s_bpm_hist[s_bpm_idx] = bpm_raw;
    s_bpm_idx = (s_bpm_idx + 1) % BPM_MEDIAN_N;
    if (s_bpm_count < BPM_MEDIAN_N)
        s_bpm_count++;

    /* Сначала медиана — «эталон» для сравнения */
    float tmp[BPM_MEDIAN_N];
    memcpy(tmp, s_bpm_hist, sizeof(tmp));
    for (int i = 0; i < s_bpm_count; i++)
        for (int j = i + 1; j < s_bpm_count; j++)
            if (tmp[j] < tmp[i])
            {
                float t = tmp[i];
                tmp[i] = tmp[j];
                tmp[j] = t;
            }

    float bpm_med = tmp[s_bpm_count / 2];

    /* если новое сырое значение отличается от медианы > 20% —
     * это выброс (100.0 при медиане 76.0 = +31%, 88.1 при 76.0 = +16%).
     * НЕ добавляем его в буфер и не отдаём наружу. Медиана продолжает
     * «держать» правильное значение. Защищает от серий выбросов,
     * которые медиана по 3 сама не отсекает. */
    if (s_bpm_count >= 3)
    {
        float dev = fabsf(bpm_raw - bpm_med) / bpm_med;
        if (dev > 0.20f)
        {
            /* Выброс — игнорируем */
            ESP_LOGD(TAG, "bpm: reject raw=%.1f (med=%.1f, dev=%.0f%%)",
                     bpm_raw, bpm_med, dev * 100.0f);
            *bpm_out = bpm_med;
            return true;
        }
    }

    *bpm_out = bpm_med;

    /* Не отдавать BPM, пока в медианном буфере не набралось
     * BPM_MEDIAN_N значений. Иначе первые 4–5 расчётов пользователь
     * видит «разогревные» 44.1 (пропуск каждого второго пика на старте),
     * которые медиана ещё не успела сгладить. */
    if (s_bpm_count < BPM_MEDIAN_N)
        return false;

    return true;
}
// ---------- SpO2 ----------

static bool calc_spo2(float *spo2_out)
{
    if (s_count < SPO2_WIN)
        return false;

    /* ---------- DC-средние ---------- */
    uint64_t sum_r = 0, sum_i = 0;
    for (int k = 0; k < SPO2_WIN; k++)
    {
        int idx = (s_idx - SPO2_WIN + k + PULSE_WIN) % PULSE_WIN;
        sum_r += s_samples[idx].red;
        sum_i += s_samples[idx].ir;
    }
    float dc_r = (float)sum_r / SPO2_WIN;
    float dc_i = (float)sum_i / SPO2_WIN;

    /* ---------- AC RMS ---------- */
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

    /* ---------- AC_I stability: защита от "палец жмут / убирают" ----------
     * При нажатии AC_I падает быстрее AC_R (IR глубже проникает),
     * R завышается, SpO2 ложно занижается (ppg20 session 1: 96 → 86 %).
     * При ослаблении контакта — наоборот. Ловим оба направления. */
    if (ac_i > s_ac_i_max)
        s_ac_i_max = ac_i;

    if (s_ac_i_max > 0.0f && ac_i < s_ac_i_max * CONFIG_PULSOX_SPO2_AC_DROP_MAX)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_acdrop = 0;
        if (++s_rej_acdrop == 1 || s_rej_acdrop % 25 == 0)
            ESP_LOGW(TAG, "spo2: AC_I drop %.0f→%.0f (%.0f%% от пика, reject #%d)",
                     s_ac_i_max, ac_i,
                     100.0f * ac_i / s_ac_i_max, s_rej_acdrop);
#endif
        return false;
    }

    /* ---------- DC-дрейф (1-я vs 2-я половина окна) ----------
     * Если DC ушёл >5 % за 8 с — палец двигался / соскочил. */
    int half = SPO2_WIN / 2;
    uint64_t sum_r1 = 0, sum_i1 = 0, sum_r2 = 0, sum_i2 = 0;
    for (int k = 0; k < half; k++)
    {
        int idx1 = (s_idx - SPO2_WIN + k + PULSE_WIN) % PULSE_WIN;
        int idx2 = (s_idx - SPO2_WIN + half + k + PULSE_WIN) % PULSE_WIN;
        sum_r1 += s_samples[idx1].red;
        sum_i1 += s_samples[idx1].ir;
        sum_r2 += s_samples[idx2].red;
        sum_i2 += s_samples[idx2].ir;
    }
    float dc_r_drift = fabsf((float)sum_r2 - (float)sum_r1) / ((float)sum_r1 + 1.0f);
    float dc_i_drift = fabsf((float)sum_i2 - (float)sum_i1) / ((float)sum_i1 + 1.0f);

    /* ---------- Производные метрики ---------- */
    float ratio = (dc_i > 1.0f) ? dc_r / dc_i : 999.0f;
    float pi = (dc_i > 1.0f) ? ac_i / dc_i : 0.0f; /* перфузионный индекс */
    float R = (dc_r > 1.0f && dc_i > 1.0f && ac_i > 0.5f)
                  ? (ac_r / dc_r) / (ac_i / dc_i)
                  : 0.0f;

    /* ---------- Дебаг: одна строка, ~1 Гц ---------- */
#ifdef MAX30102_DEBUG
    static int s_dbg_cnt = 0;
    s_dbg_cnt++;
    if (s_dbg_cnt == 1 || s_dbg_cnt % 5 == 0)
    {
        ESP_LOGI(TAG,
                 "spo2: R=%.3f ratio=%.3f PI=%.2f%% "
                 "dcR=%.0f dcI=%.0f acR=%.0f acI=%.0f "
                 "driftR=%.2f%% driftI=%.2f%%",
                 R, ratio, pi * 100.0f, dc_r, dc_i, ac_r, ac_i,
                 dc_r_drift * 100.0f, dc_i_drift * 100.0f);
    }
#endif

    /* ---------- Валидация ---------- */

    /* 0) DC вообще есть? */
    if (dc_r < 1.0f || dc_i < 1.0f)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_dc = 0;
        if (++s_rej_dc == 1 || s_rej_dc % 25 == 0)
            ESP_LOGW(TAG, "spo2: DC too low (dcR=%.0f dcI=%.0f, reject #%d)",
                     dc_r, dc_i, s_rej_dc);
#endif
        return false;
    }

    /* 1) Перфузия — самый честный индикатор контакта */
    if (pi < CONFIG_PULSOX_SPO2_MIN_PI)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_pi = 0;
        if (++s_rej_pi == 1 || s_rej_pi % 25 == 0)
            ESP_LOGW(TAG, "spo2: low PI=%.2f%% (reject #%d)",
                     pi * 100.0f, s_rej_pi);
#endif
        return false;
    }

    /* 2) DC стабильность — палец не дёргается */
    if (dc_r_drift > CONFIG_PULSOX_SPO2_MAX_DC_DRIFT ||
        dc_i_drift > CONFIG_PULSOX_SPO2_MAX_DC_DRIFT)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_drift = 0;
        if (++s_rej_drift == 1 || s_rej_drift % 25 == 0)
            ESP_LOGW(TAG, "spo2: DC drift R=%.2f%% I=%.2f%% (reject #%d)",
                     dc_r_drift * 100.0f, dc_i_drift * 100.0f, s_rej_drift);
#endif
        return false;
    }

    /* 3) Красный не «подтекает» мимо пальца.
     * Отражательный датчик: нормальный DC_R/DC_I = 0.6–0.95. */
    if (ratio > CONFIG_PULSOX_SPO2_DC_RATIO_MAX)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_ratio = 0;
        if (++s_rej_ratio == 1 || s_rej_ratio % 25 == 0)
            ESP_LOGW(TAG, "spo2: high ratio=%.3f (>%.3f, reject #%d)",
                     ratio, CONFIG_PULSOX_SPO2_DC_RATIO_MAX, s_rej_ratio);
#endif
        return false;
    }

    /* 4) AC амплитуда */
    if (ac_r < MIN_AC_AMPLITUDE || ac_i < MIN_AC_AMPLITUDE)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_ac = 0;
        if (++s_rej_ac == 1 || s_rej_ac % 25 == 0)
            ESP_LOGW(TAG, "spo2: low AC (acR=%.0f acI=%.0f, reject #%d)",
                     ac_r, ac_i, s_rej_ac);
#endif
        return false;
    }

    /* 5) R в физиологичном диапазоне */
    if (R < 0.45f || R > 0.9f)
    {
#ifdef MAX30102_DEBUG
        static int s_rej_r = 0;
        if (++s_rej_r == 1 || s_rej_r % 25 == 0)
            ESP_LOGW(TAG, "spo2: R=%.3f out of [0.45, 0.9] (reject #%d)",
                     R, s_rej_r);
#endif
        return false;
    }

    /* R-stability: движение посреди сессии */
    static float s_R_prev = 0.0f;
    static int64_t s_R_prev_ts = 0;

    int64_t now_r = esp_timer_get_time();
    if (s_R_prev > 0.0f && (now_r - s_R_prev_ts) < 3000000LL)
    {
        float dev = fabsf(R - s_R_prev) / s_R_prev;
        if (dev > 0.25f)
        {
#ifdef MAX30102_DEBUG
            static int s_rej_rjump = 0;
            if (++s_rej_rjump == 1 || s_rej_rjump % 25 == 0)
                ESP_LOGW(TAG, "spo2: R jump %.3f→%.3f (%.0f%%, reject #%d)",
                         s_R_prev, R, dev * 100.0f, s_rej_rjump);
#endif
            s_R_prev = R;
            s_R_prev_ts = now_r;
            return false;
        }
    }
    s_R_prev = R;
    s_R_prev_ts = now_r;

    /* ---------- SpO2 по формуле Maxim ---------- */
    float s = -45.060f * R * R + 30.354f * R + 94.845f;
    if (s > 100.0f)
        s = 100.0f;
    if (s < 70.0f)
        return false;

    /* ---------- Медиана по 3 ---------- */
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

    reading->valid = reading->hr_valid = false;
    reading->oxygen = reading->heart_rate = 0.0f;
    reading->timestamp_us = 0;
    reading->error = ESP_OK;

    if (s_dev == NULL)
    {
        reading->error = ESP_ERR_PULSOX_NOT_INITIALIZED;
        return;
    }

    /* FIX: если датчик в shutdown — читать нечего */
    if (s_pulsox_sleeping)
    {
        reading->error = ESP_ERR_INVALID_STATE;
        return;
    }

    uint8_t wr, rd, ovf;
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

    if (ovf > 0)
    {
        ESP_LOGW(TAG, "FIFO overflow (ovf=%u) — soft reset", ovf);
        max30102_write_reg(REG_MODE_CONFIG, 0x02);
        vTaskDelay(pdMS_TO_TICKS(2));
        max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
        max30102_write_reg(REG_OVF_COUNTER, 0x00);
        max30102_write_reg(REG_FIFO_RD_PTR, 0x00);
        max30102_write_reg(REG_MODE_CONFIG, MODE_SPO2);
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
        }

        s_samples[s_idx].red = red;
        s_samples[s_idx].ir = ir;
        s_samples[s_idx].ir_filt = biquad_step(&s_bp_ir, (float)ir);
        s_samples[s_idx].ts = sample_ts;
        s_idx = (s_idx + 1) % PULSE_WIN;
        if (s_count < PULSE_WIN)
            s_count++;

#ifdef MAX30102_DEBUG
        // printf("PPG_F,%ld\n",
        //        (long)(s_samples[(s_idx - 1 + PULSE_WIN) % PULSE_WIN].ir_filt * 100));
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

    if (s_settle_count > (SETTLE_SAMPLES + SPO2_WIN) && calc_spo2(&spo2))
    {
        reading->valid = true;
        reading->oxygen = spo2;
    }

    if (calc_heart_rate(&bpm))
    {
        reading->hr_valid = true;
        reading->heart_rate = bpm;
    }

    /* --- BPM stability gate: SpO2 только при стабильном BPM --- */
    int64_t now_us = esp_timer_get_time();

    if (reading->hr_valid)
    {
        bool bpm_jumped = (s_last_bpm_val > 0.0f) &&
                          (fabsf(reading->heart_rate - s_last_bpm_val) / s_last_bpm_val > CONFIG_PULSOX_BPM_JUMP_THRESHOLD);

        if (bpm_jumped || s_bpm_stable_since == 0)
        {
            s_bpm_stable_since = now_us;
#ifdef MAX30102_DEBUG
            ESP_LOGD(TAG, "spo2 gate: BPM %s (%.1f, prev %.1f) — timer reset",
                     bpm_jumped ? "jumped" : "first",
                     reading->heart_rate, s_last_bpm_val);
#endif
        }
        s_last_bpm_val = reading->heart_rate;
    }

    if (reading->valid)
    {
        bool spo2_ok = reading->hr_valid && s_bpm_stable_since > 0 && (now_us - s_bpm_stable_since) >= CONFIG_PULSOX_BPM_STABLE_TIME_US;
        if (!spo2_ok)
        {
            reading->valid = false;
#ifdef MAX30102_DEBUG
            static int s_gate_cnt = 0;
            if (++s_gate_cnt == 1 || s_gate_cnt % 25 == 0)
                ESP_LOGW(TAG, "spo2 gated: hr_valid=%d stable_us=%lld (gate #%d)",
                         reading->hr_valid,
                         (long long)(s_bpm_stable_since > 0
                                         ? now_us - s_bpm_stable_since
                                         : -1),
                         s_gate_cnt);
#endif
        }
    }

    if (reading->valid || reading->hr_valid)
        reading->error = ESP_OK;
    else
        reading->error = ESP_ERR_PULSOX_SIGNAL_INVALID;
}
