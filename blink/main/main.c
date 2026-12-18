/* Душнила — автономный контроль состояния атмосферы в помещении
 * Сетевые функции вынесены в компонент wireless_manager.
 *
 * Индикация ошибок Wi-Fi внешним светодиодом (BLINK_GPIO_2):
 *   Число миганий (интервал 0.3 с, затем пауза 2 с):
 *     1 — Неизвестная ошибка
 *     2 — Сеть (AP) не найдена ................ WIFI_REASON_NO_AP_FOUND
 *     3 — Ошибка аутентификации (неверный пароль) WIFI_REASON_AUTH_FAIL
 *     4 — Таймаут 4-way handshake ............. WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT
 *     5 — Ошибка ассоциации ................... WIFI_REASON_ASSOC_FAIL
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#define PPG_DEBUG 1
#define MAX30102_DEBUG_INT 1 // отладка прерываний пульсоксиметра

/* FreeRTOS — строго первым */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "sdkconfig.h"
#include "driver/i2c_master.h"

#include "wireless_manager.h"
#include "PulsOximeter.h"
#include "BME280.h"

static const char *TAG = "Dushnila";

#define BLINK_GPIO CONFIG_BLINK_GPIO
#define BLINK_GPIO_2 CONFIG_BLINK_GPIO_2

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "1.0"
#endif

#ifdef CONFIG_MDNS_HOST_NAME
#define MDNS_HOSTNAME CONFIG_MDNS_HOST_NAME
#else
#define MDNS_HOSTNAME "dushnila"
#endif
#ifdef CONFIG_MDNS_INSTANCE_NAME
#define MDNS_INSTANCE CONFIG_MDNS_INSTANCE_NAME
#else
#define MDNS_INSTANCE "Dushnila"
#endif

/* Период опроса сенсоров, мс */
#define SENSOR_POLL_PERIOD_MS 200

/* Конфигурация подключенного оборудования */
static uint8_t HW_BME_280 = 0;
static uint8_t HW_SGD40 = 0;
static uint8_t HW_MAX30102 = 0;

static pulseoximeter_reading_t oxygen_reading;

/* ---------- I2C ---------- */

int scan_i2c_bus(const char *bus_name, i2c_master_bus_handle_t bus)
{
    int count = 0;
    ESP_LOGI("SCAN", "###### %s bus scan started!", bus_name);
    for (uint8_t addr = 1; addr < 127; addr++)
    {
        if (i2c_master_probe(bus, addr, 50) == ESP_OK)
        {
            ESP_LOGI("SCAN", ">>> Found I2C device at 0x%02X", addr);
            count++;
        }
    }
    ESP_LOGI("SCAN", "###### Scan finished!");
    return count;
}

static void setup_i2c(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = 21,
        .scl_io_num = 22,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    // i2c_master_bus_config_t pulse_bus_cfg = {
    //     .i2c_port = I2C_NUM_1,
    //     .sda_io_num = 25,
    //     .scl_io_num = 26,
    //     .clk_source = I2C_CLK_SRC_DEFAULT,
    //     .glitch_ignore_cnt = 7,
    //     .flags.enable_internal_pullup = true,
    // };

    // i2c_master_bus_handle_t pulse_bus;
    // ESP_ERROR_CHECK(i2c_new_master_bus(&pulse_bus_cfg, &pulse_bus));
    // scan_i2c_bus("pulsoximeter bus", pulse_bus);

    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    scan_i2c_bus("main bus", bus);

    if (bme280_init(bus) != ESP_OK)
    {
        ESP_LOGE(TAG, "BME280 не найден");
    }
    else
    {
        HW_BME_280 = 1;
        bme280_reading_t r;
        bme280_get_reading(&r); /* контрольный запрос */
    }

    if (pulsoximeter_init(bus) != ESP_OK)
    {
        ESP_LOGE(TAG, "Пульсоксиметр не найден");
    }
    else
    {
        HW_MAX30102 = 1;
        if (pulsoximeter_sleep() != ESP_OK)
        {
            ESP_LOGW(TAG, "Cannot put GY-MAX30102 into sleep mode");
        }
    }
}

/* ---------- Callback для web-эндпоинта /oxygen ---------- */

static bool get_oxygen_cb(float *oxygen, float *pulse)
{
    if (!oxygen_reading.valid)
        return false;
    *oxygen = oxygen_reading.oxygen;
    *pulse = oxygen_reading.heart_rate;
    return true;
}

/* ---------- Точка входа ---------- */

void app_main(void)
{
    setup_i2c();

    wireless_manager_config_t wcfg = {
        .ssid = CONFIG_WIFI_NAME,
        .password = CONFIG_WIFI_PASSWORD,
        .mdns_hostname = MDNS_HOSTNAME,
        .mdns_instance = MDNS_INSTANCE,
        .firmware_version = FIRMWARE_VERSION,
        .web_port = 80,
        .has_bme280 = (HW_BME_280 != 0),
        .has_sgd40 = (HW_SGD40 != 0),
        .has_max30102 = (HW_MAX30102 != 0),
        .indicator_gpio = BLINK_GPIO,
        .error_blink_gpio = BLINK_GPIO_2,
        .blink_period_ms = CONFIG_BLINK_PERIOD,
        .get_oxygen = get_oxygen_cb,
    };

    if (wireless_manager_start(&wcfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "Wireless init failed — LED error indication only");
    }

    /* ---------- основной цикл: только датчики ---------- */

    while (1)
    {
        // #if PPG_DEBUG
        //         uint32_t ir_raw = 0;
        //         if (pulsoximeter_get_raw_ir(&ir_raw) == ESP_OK)
        //         {
        //             printf("PPG,%lu\n", (unsigned long)ir_raw);
        //         }
        // #endif
        // pulsoximeter_get_reading(&oxygen_reading);
        // /* FIX: логируем SpO2 и BPM независимо. Раньше стояло `valid && ...`,
        //  * и если SpO2 ещё не готов (транзиент BPF в окне SPO2_WIN),
        //  * BPM (hr_valid) тоже не печатался, хотя был посчитан. */
        // if (oxygen_reading.valid)
        // {
        //     ESP_LOGI(TAG, "SpO2 = %.1f %%  (t=%lld us)",
        //              oxygen_reading.oxygen,
        //              (long long)oxygen_reading.timestamp_us);
        // }
        // if (oxygen_reading.hr_valid)
        // {
        //     ESP_LOGI(TAG, "BPM  = %.1f  (t=%lld us)",
        //              oxygen_reading.heart_rate,
        //              (long long)oxygen_reading.timestamp_us);
        // }
#ifdef MAX30102_DEBUG_INT
        // else if (oxygen_reading.error == ESP_ERR_PULSOX_FIFO_EMPTY)
        // {
        //     /* штатно: данных ещё нет */
        // }
        // else if (oxygen_reading.error == ESP_ERR_PULSOX_SIGNAL_INVALID)
        // {
        //     ESP_LOGW("", "No finger / weak signal");
        // }
        // else
        // {
        //     ESP_LOGE(TAG, "Read error: %s",
        //              esp_err_to_name(oxygen_reading.error));
        // }
        ESP_LOGI(TAG, "=== STATE: sleeping=%d, finger=%d ===",
                 pulsoximeter_is_sleeping(),
                 pulsoximeter_finger_present());

        if (pulsoximeter_sleep() != ESP_OK)
            ESP_LOGE(TAG, "sleep() FAILED");
        else
            ESP_LOGI(TAG, "-> entered SHUTDOWN");

        vTaskDelay(pdMS_TO_TICKS(5000));

        if (pulsoximeter_wake() != ESP_OK)
            ESP_LOGE(TAG, "wake() FAILED");
        else
            ESP_LOGI(TAG, "-> OUT of shutdown (MODE=0x03)");

        if (pulsoximeter_wait_for_finger(15000) != ESP_OK)
            ESP_LOGW(TAG, "wait_for_finger TIMEOUT");
        else
            ESP_LOGI(TAG, "-> FINGER detected, measurement phase");

        /* measurement phase 15 sec */
        for (int i = 0; i < 75; i++)
        {
            pulseoximeter_reading_t r;
            pulsoximeter_get_reading(&r);
            if (r.valid)
                ESP_LOGI(TAG, "SpO2 = %.1f %%", r.oxygen);
            if (r.hr_valid)
                ESP_LOGI(TAG, "BPM  = %.1f", r.heart_rate);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
#endif

        if (HW_BME_280)
        {
            bme280_reading_t r;
            bme280_get_reading(&r);
        }

        vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_PERIOD_MS));
    }
}
