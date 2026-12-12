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

// #define BM280_DEBUG 0

static const char *TAG = "BME280";
static i2c_master_dev_handle_t s_dev = NULL;

// Регистры устройства

#define REG_MODE_CONFIG 0x09
#define REG_FIFO_DATA 0x07

#define REG_PART_ID 0xFF

// ============================================================
//  Регистры данных (data registers)
// ============================================================
#define REG_HUM_LSB 0xFE    // Влажность, младший байт (XLSB-подобный регистр hum[7:0])
#define REG_HUM_MSB 0xFD    // Влажность, старший байт hum[15:8]
#define REG_TMP_XLSB 0xFC   // Температура, XLSB — младшие 4 бита (temp[3:0] в старшей тетраде)
#define REG_TMP_LSB 0xFB    // Температура, LSB — temp[11:4]
#define REG_TMP_MSB 0xFA    // Температура, MSB — temp[19:12]
#define REG_PRESS_XLSB 0xF9 // Давление, XLSB — младшие 4 бита (press[3:0] в старшей тетраде)
#define REG_PRESS_LSB 0xF8  // Давление, LSB — press[11:4]
#define REG_PRESS_MSB 0xF7  // Давление, MSB — press[19:12]

// ============================================================
//  Регистры конфигурации и управления
// ============================================================
#define REG_CONFIG 0xF5    // Конфигурация: t_sb[7:5], filter[4:2], spi3w_en[0]
#define REG_CTRL_MEAS 0xF4 // Управление: osrs_t[7:5], osrs_p[4:2], mode[1:0]
#define REG_STATUS 0xF3    // Статус: bit3 = measuring, bit0 = im_update
#define REG_CTRL_HUM 0xF2  // Управление влажностью: osrs_h[2:0]
#define REG_RESET 0xE0     // Soft-reset: записать 0xB6 (остальное игнорируется)

// ============================================================
//  Идентификация чипа
// ============================================================
#define REG_ID 0xD0 // Chip ID: 0x60 = BME280, 0x58 = BMP280

// ============================================================
//  Блок 1 калибровки: 0x88..0xA1 (26 байт)
//  Содержит: dig_T1..dig_T3 (0x88..0x8D),
//            dig_P1..dig_P9 (0x8E..0x9F),
//            reserved       (0xA0),
//            dig_H1         (0xA1)
// ============================================================
#define REG_CALIB_0 0x88   // Начало блока 1 (младший байт dig_T1)
#define REG_CALIB_0_LEN 26 // Длина блока 1: 0xA1 - 0x88 + 1 = 26 байт
#define REG_CALIB_H1 0xA1  // Отдельный 8-битный регистр dig_H1 (внутри блока 1)

// ============================================================
//  Блок 2 калибровки: 0xE1..0xE7 (7 байт)
//  Содержит: dig_H2 (0xE1..0xE2), dig_H3 (0xE3),
//            dig_H4/dig_H5 (0xE4..0xE6, общий байт 0xE5),
//            dig_H6 (0xE7)
// ============================================================
#define REG_CALIB_H 0xE1  // Начало блока 2 (младший байт dig_H2)
#define REG_CALIB_H_LEN 7 // Длина блока 2: 0xE7 - 0xE1 + 1 = 7 байт
// Всего присутствует 42 регистра с калибровочными данными. Доступны только в режиме READ ONLY

// Идентификатор PART ID - семейство чипов
#define BME280_PART_ID 0x80
// Идентификаторы чипов, считываются из REG_ID, необходимы для обнаружения перемаркированных
// злодеями кристаллов
#define CHIP_ID_BMP280_SAMPLE_1 0x56 // BMP280 - образцы
#define CHIP_ID_BMP280_SAMPLE_2 0x57
#define CHIP_ID_BMP280_MASS 0x58 // BMP280 - серийное производство
#define CHIP_ID_BME280 0x60      // BME280

// калибровочные данные, загружаем однократно при инициализации устройства

typedef struct
{
    uint16_t dig_T1;
    int16_t dig_T2;
    int16_t dig_T3;

    uint16_t dig_P1;
    int16_t dig_P2;
    int16_t dig_P3;
    int16_t dig_P4;
    int16_t dig_P5;
    int16_t dig_P6;
    int16_t dig_P7;
    int16_t dig_P8;
    int16_t dig_P9;

    uint8_t dig_H1;
    int16_t dig_H2;
    uint8_t dig_H3;
    int16_t dig_H4;
    int16_t dig_H5;
    int8_t dig_H6;

    int32_t t_fine; // общий для T/P/H
} bme280_calib_data_t;

bme280_calib_data_t calibration_data;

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

static esp_err_t bme280_packet_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, 1000);
}

/* ================= Bosch функции ==================== */

void bme280_parse_calibration_data(bme280_calib_data_t *cal, const uint8_t p1[26], const uint8_t p2[7])
{
    cal->dig_T1 = (uint16_t)(p1[1] << 8 | p1[0]);
    cal->dig_T2 = (uint16_t)(p1[3] << 8 | p1[2]);
    cal->dig_T3 = (uint16_t)(p1[5] << 8 | p1[4]);

    cal->dig_P1 = (uint16_t)(p1[7] << 8 | p1[6]);
    cal->dig_P2 = (int16_t)((uint16_t)p1[9] << 8 | p1[8]);
    cal->dig_P3 = (uint16_t)(p1[11] << 8 | p1[10]);
    cal->dig_P4 = (uint16_t)(p1[13] << 8 | p1[12]);
    cal->dig_P5 = (uint16_t)(p1[15] << 8 | p1[14]);
    cal->dig_P6 = (uint16_t)(p1[17] << 8 | p1[16]);
    cal->dig_P7 = (uint16_t)(p1[19] << 8 | p1[18]);
    cal->dig_P8 = (uint16_t)(p1[21] << 8 | p1[20]);
    cal->dig_P9 = (uint16_t)(p1[23] << 8 | p1[22]);

    cal->dig_H1 = p1[25];
    cal->dig_H2 = (uint16_t)(p2[1] << 8 | p2[0]);
    cal->dig_H3 = p2[2];

    cal->dig_H4 = (int16_t)(((int8_t)p2[3] << 4) | (p2[4] & 0x0F));
    cal->dig_H5 = (int16_t)(((int8_t)p2[5] << 4) | (p2[4] >> 4));
    cal->dig_H6 = (int8_t)p2[6];
}

// Функции наложения калибровочных данных по алгоритмам Bosch

// Возвращает температуру в сотых градусах Цельсия
int32_t bme280_compensate_T(bme280_calib_data_t *cal, int32_t adc_T)
{
    int32_t var1, var2, T;
    var1 = ((((adc_T >> 3) - ((int32_t)cal->dig_T1 << 1))) * ((int32_t)cal->dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)cal->dig_T1)) *
              ((adc_T >> 4) - ((int32_t)cal->dig_T1))) >>
             12) *
            ((int32_t)cal->dig_T3)) >>
           14;
    cal->t_fine = var1 + var2;
    T = (cal->t_fine * 5 + 128) >> 8;
#ifdef BM280_DEBUG
    ESP_LOGI(TAG, "t_fine = %ld", (long)cal->t_fine);
#endif
    return T;
}

// Возвращает давлениеа в Паскалях, но с оговорками
// Чтобы получить целые Паскали необходимо разделить результат на 256
// Por ejemplo: 25907200 / 256 = 101200 Па = 1012 гПа
uint32_t bme280_compensate_P(bme280_calib_data_t *cal, int32_t adc_P)
{
    int64_t var1, var2, p;
    var1 = ((int64_t)cal->t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)cal->dig_P6;
    var2 += ((var1 * (int64_t)cal->dig_P5) << 17);
    var2 += (((int64_t)cal->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)cal->dig_P3) >> 8) +
           ((var1 * (int64_t)cal->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)cal->dig_P1) >> 33;

    if (var1 == 0)
    {
        return 0;
    }
    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;

    var1 = (((int64_t)cal->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)cal->dig_P8) * p) >> 19; // ✅ ДОБАВЛЕНО

    p = ((p + var1 + var2) >> 8) + (((int64_t)cal->dig_P7) << 4);

#ifdef BM280_DEBUG
    ESP_LOGI(TAG, "P: var1=%lld var2=%lld p=%lld → q24=%lu",
             (long long)var1, (long long)var2, (long long)p, (unsigned long)(uint32_t)p);
#endif

    return (uint32_t)p;
}

// Возвращает влажность в формате Q22.10 в %RH
// Для получения целых процентоав необходимо раделить на 1024
// Por ejemplo : 47445 / 1024 = 46.33 %RH
uint32_t bme280_compensate_H(bme280_calib_data_t *cal, int32_t adc_H)
{
    int32_t var1, var2;
    var1 = (cal->t_fine - ((int32_t)76800));
    var1 = (((((adc_H << 14) - (((int32_t)cal->dig_H4) << 20) - (((int32_t)cal->dig_H5) * var1)) +
              ((int32_t)16384)) >>
             15) *
            (((((((var1 * ((int32_t)cal->dig_H6)) >> 10) *
                 (((var1 * ((int32_t)cal->dig_H3)) >> 11) + ((int32_t)32768))) >>
                10) +
               ((int32_t)2097152)) *
                  ((int32_t)cal->dig_H2) +
              8192) >>
             14));
    var2 = var1 >> 15;
    var1 = (var1 - ((((var2 * var2) >> 7) * (int32_t)cal->dig_H1) >> 4));

    var1 = (var1 < 0 ? 0 : var1);
    var1 = (var1 > 419430400 ? 419430400 : var1);

    return (uint32_t)(var1 >> 12);
}

/* ===================  Функции API =================== */

// Возвращает ESP_OK при обнаружении сенсора bme280, иначе — ESP_ERR_BME280_NOT_FOUND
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
                ESP_LOGE(TAG, "Chip :: unknown. id 0x%02X", chip_id);
            }
        }
    }
    ESP_LOGI(TAG, ">>> bme280_PartID found and checked!");

    // 3) Software reset и ожидание готовности
    bme280_reset();

    ESP_LOGI(TAG, ">>> bme280 reset passed!");

    // 4. Считываем калибровочные данные сенсора

    uint8_t calib_part1[REG_CALIB_0_LEN]; // 26 байт
    uint8_t calib_part2[REG_CALIB_H_LEN]; // 7 байт

    if (bme280_packet_read(REG_CALIB_0, calib_part1, REG_CALIB_0_LEN) != ESP_OK)
    {
        ESP_LOGE(TAG, "Cannot load calibration part 1");
        return ESP_ERR_BME280_READ_ERROR;
    }
    if (bme280_packet_read(REG_CALIB_H, calib_part2, REG_CALIB_H_LEN) != ESP_OK)
    {
        ESP_LOGE(TAG, "Cannot load calibration part 2");
        return ESP_ERR_BME280_READ_ERROR;
    }
    // перегрузка сырых калибровочных данных в структуру
    bme280_parse_calibration_data(&calibration_data, calib_part1, calib_part2);

    ESP_LOGI(TAG, "T1=%u T2=%d T3=%d P1=%u P2=%d P9=%d H1=%u H2=%d H3=%u H4=%d H5=%d H6=%d",
             calibration_data.dig_T1, calibration_data.dig_T2, calibration_data.dig_T3,
             calibration_data.dig_P1, calibration_data.dig_P2, calibration_data.dig_P9,
             calibration_data.dig_H1, calibration_data.dig_H2, calibration_data.dig_H3,
             calibration_data.dig_H4, calibration_data.dig_H5, calibration_data.dig_H6);

    // 4.1. Проверка валидности калибровочных данных
    if (calibration_data.dig_P1 < 30000 || calibration_data.dig_P1 > 40000)
    {
        ESP_LOGE(TAG, "Ошибочные калибровочные данные в сенсоре - P1 = 0x%0X", calibration_data.dig_P1);
    }
    if (calibration_data.dig_H1 == 0 || calibration_data.dig_H1 == 0xFF)
    {
        ESP_LOGE(TAG, "Ошибочные калибровочные данные в сенсоре - H1 = 0x%0X", calibration_data.dig_H1);
    }

    // 5. Настройка коэффициентов усреднения для измеряемых параметров
    // ВАЖНО: ctrl_hum (0xF2) применяется только при следующей записи в ctrl_meas (0xF4).
    if (bme280_write_reg(REG_CTRL_HUM, 0x01) != ESP_OK)
    { // osrs_h = 001 (x1)
        ESP_LOGE(TAG, "Cannot set up Humidity oversampling");
        return ESP_ERR_BME280_NOT_INITIALIZED;
    }
    else
    {
        // osrs_t = 001 (x1), osrs_p = 001 (x1), mode = 01 (Forced, одно измерение)
        if (bme280_write_reg(REG_CTRL_MEAS, 0x25) != ESP_OK)
        {
            ESP_LOGE(TAG, "Cannot set up Temperature and Pressure oversampling");
            return ESP_ERR_BME280_NOT_INITIALIZED;
        }
    }

    // 6. Небольшая задержка перед первым измерением
    vTaskDelay(pdMS_TO_TICKS(50));

    return ESP_OK;
}

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_BME280_READ_ERROR
void bme280_get_reading(bme280_reading_t *reading)
{

    // однокартное измерение в режиме forced mode. Для снижения влияния
    // самонагрева датчика при постоянном измерении
    bme280_write_reg(REG_CTRL_MEAS, 0x25); // osrs_t=x1, osrs_p=x1, mode=01 (Forced)
    vTaskDelay(pdMS_TO_TICKS(10));         // дать время на измерение

    // считываем данные из сенсора
    uint8_t raw[8] = {0};
    if (bme280_packet_read(REG_PRESS_MSB, raw, 8) != ESP_OK)
    {
        reading->valid = 0;
        reading->error = ESP_ERR_BME280_READ_ERROR;
        return;
    }

#ifdef BM280_DEBUG
    ESP_LOGI(TAG, "raw: %02X %02X %02X %02X %02X %02X %02X %02X",
             raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7]);
#endif

    // извлекаем параметры из пришедщего пакета
    int32_t adc_P = ((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | (raw[2] >> 4);
    int32_t adc_T = ((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | (raw[5] >> 4);
    int32_t adc_H = ((uint32_t)raw[6] << 8) | (uint32_t)raw[7];

    // расчет компенсаторных поправок сырого вывода из кристалла
    int32_t temp_c100 = bme280_compensate_T(&calibration_data, adc_T);

#ifdef BM280_DEBUG
    ESP_LOGI(TAG, "before P: t_fine=%ld P1=%u P2=%d P9=%d",
             (long)calibration_data.t_fine,
             calibration_data.dig_P1, calibration_data.dig_P2, calibration_data.dig_P9);
#endif

    uint32_t press_q24 = bme280_compensate_P(&calibration_data, adc_P);
    uint32_t hum_q22 = bme280_compensate_H(&calibration_data, adc_H);

    // Конвертация в нормальные единицы
    uint64_t press_pa = press_q24 >> 8;            // переаод авления в паскали
    uint32_t press_nmg = (press_pa * 100) / 13332; // кузявные мм.рт.ст.
    uint32_t hum_x100 = (hum_q22 * 100) >> 10;     // вланость в сотых долях процента

#ifdef BM280_DEBUG
    ESP_LOGI(TAG, "q24=%lu pa=%lu nmg=%lu q22=%lu x100=%lu",
             (unsigned long)press_q24, (unsigned long)press_pa,
             (unsigned long)press_nmg, (unsigned long)hum_q22,
             (unsigned long)hum_x100);
#endif

    ESP_LOGI(TAG, "T: %ld.%02ld C | P: %lu Па (%lu мм,рт.ст.) | H: %lu.%02lu %%",
             (long)(temp_c100 / 100), labs(temp_c100 % 100),
             (unsigned long)press_pa, (unsigned long)press_nmg,
             (unsigned long)(hum_x100 / 100), (unsigned long)(hum_x100 % 100));

    // формируем выходной пакет для обработки
    reading->error = ESP_OK;
    reading->valid = true;
    reading->temperature = temp_c100 / 100.0f;
    reading->humidity = hum_x100 / 100.0f;
    reading->pressure_nmg = press_nmg;
    reading->pressure_pa = press_pa;
}

// программный сброс сенсора, в соответствии с документацией Bosh пишем
// хардкорное значение. После этого остается ждвть, пока не будет сброшен бит
// im_update в регистре статуса.
void bme280_reset()
{
    bme280_write_reg(REG_RESET, 0xB6);
    // ожидание готовности
    uint8_t status = 1;
    uint16_t counter = 0;
    uint8_t tmp;
    while (status && counter < 100)
    {
        esp_err_t err = bme280_read_reg(REG_CONFIG, &tmp);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Cannot read status! Abort reset sequence");
            return;
        }
        status = tmp & 0x01;
        vTaskDelay(5);
    }
}
