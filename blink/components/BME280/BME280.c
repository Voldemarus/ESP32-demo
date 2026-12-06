/**
 * BME280.с -  Компонент для работы с сенсором BME280
 *
 * (С) 2026, Geomatix Laboratory s.r.o, MIT License
 *
 */

#include "BME280.h"

#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "BME280";
static i2c_master_dev_handle_t s_dev = NULL;

// Регистры устройства

#define REG_MODE_CONFIG 0x09
#define REG_FIFO_DATA 0x07

#define REG_PART_ID 0xFF

// Решистры, специфичные для BME280
#define REG_HUM_LSB 0xFE
#define REG_HUM_MSB 0xFD
#define REG_TMP_XLSB 0XFC
#define REG_TMP_LSB 0xFB
#define REG_TML_MSB 0xFA
#define REG_PRESS_XLSB 0xF9
#define REg_PRESS_LSB 0xF8
#define REG_PRESS_MSB 0xF7
#define REG_CONFIG 0xF5
#define REG_CTRL_MEAS 0xF4
#define REG_STATUS 0xF3 // Measuring - Bit3 im_update - Bit0
#define REG_CTRL_NUM 0xF2
#define REG_CALIB_26 0xE1 // Калибровочные данные вторая часть
#define REG_CALIB_41 0xF0
#define REG_RESET 0xE0
#define REG_ID 0xD0      // Идентификатор чипа
#define REG_CALIB_0 0x88 // Калибровочные данные первая часть
#define REG_CALIB_25 0xA1

// Всего присутствует 42 регистра с калибровочными данными. Доступны только в режиме READ ONLY

// Идентификатор PART ID - семейство чипов
#define BME280_PART_ID 0x80
// Идентификаторы чипов, считываются из REG_ID, необходимы для обнаружения перемаркированных
// злодеями кристаллов
#define CHIP_ID_BMP280_SAMPLE_1 0x56 // BMP280 - образцы
#define CHIP_ID_BMP280_SAMPLE_2 0x57
#define CHIP_ID_BMP280_MASS 0x58 // BMP280 - серийное производство
#define CHIP_ID_BME280 0x60      // BME280

// ---------- Низкоуровневый I2C ----------
// Функции дублируются в каждом компоненте для обеспечения переносимости
// компонентов с минимальными дополнительными движениями

static esp_err_t bme280_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

static esp_err_t bme280_read_reg(uint8_t reg, uint8_t *out)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, 1, 100);
}

static esp_err_t bme280_read_fifo_sample(uint32_t *red, uint32_t *ir)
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

/* ===================  Функции API =================== */

// Возвращает ESP_OK при обнаружении ченсора bme280, иначе — ESP_ERR_BME280_NOT_FOUND
esp_err_t bme280_init(i2c_master_bus_handle_t bus_handle)
{
    if (bus_handle == NULL)
        return ESP_ERR_INVALID_ARG;

    // 1) Добавить устройство на шину
    if (s_dev == NULL)
    {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = BME280_ADDR,
            .scl_speed_hz = 100000, // стандартная скорость - 100 KHz
        };
        esp_err_t err = i2c_master_bus_add_device(bus_handle, &cfg, &s_dev);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "add_device: %s", esp_err_to_name(err));
            return err;
        }
    }
    ESP_LOGI(TAG, ">>> bme280_init found on bus!");

    // 2) Проверка PART_ID
    uint8_t part_id = 0;
    if (bme280_read_reg(REG_PART_ID, &part_id) != ESP_OK)
    {
        ESP_LOGE(TAG, "no ACK from 0x%02X", BME280_ADDR);
        return ESP_ERR_BME280_NOT_FOUND;
    }
    if (part_id != BME280_PART_ID)
    {
        ESP_LOGE(TAG, "wrong PART_ID 0x%02X", part_id);
        return ESP_ERR_BME280_NOT_FOUND;
    }
    else
    {
        // Считываем идентификатор чипа
        uint8_t chip_id = 0;
        if (bme280_read_reg(REG_ID, &chip_id) != ESP_OK)
        {
            ESP_LOGE(TAG, "cannot read chip_id on address 0x%02X", REG_ID);
            return ESP_ERR_BME280_NOT_FOUND;
        }
        else
        {
            if (chip_id == CHIP_ID_BMP280_SAMPLE_1 ||
                chip_id == CHIP_ID_BMP280_SAMPLE_2)
            {
                ESP_LOGI(TAG, "Chip :: BMP280 sample");
            }
            else if (chip_id == CHIP_ID_BMP280_MASS)
            {
                ESP_LOGI(TAG, "Chip :: BMP280 mass production");
            }
            else if (chip_id == CHIP_ID_BME280)
            {
                ESP_LOGI(TAG, "Chip :: BME280 native");
            }
            else
            {
                ESP_LOGI(TAG, "Chip :: unknown. id 0x%02X", chip_id);
            }
        }
    }
    ESP_LOGI(TAG, ">>> bme280_PartID found and checked!");

    // 3) Software reset и ожидание готовности
    if (bme280_write_reg(REG_MODE_CONFIG, 0x40) != ESP_OK)
        return ESP_ERR_BME280_NOT_FOUND;
    for (int i = 0; i < 50; i++)
    {
        uint8_t mode = 0xFF;
        if (bme280_read_reg(REG_MODE_CONFIG, &mode) == ESP_OK && !(mode & 0x40))
            break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    ESP_LOGI(TAG, ">>> bme280 reset passed!");

    return ESP_OK;
}

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_BME280_FIFO_EMPTY
void bme280_get_reading(bme280_reading_t *reading)
{
}

// программный сброс сенсора, в соответствии с документацией Bosh пишем
// хардкорное значение
void bme280_reset()
{
    bme280_write_reg(REG_RESET, 0xB6);
}
