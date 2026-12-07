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
#define REG_TMP_MSB 0xFA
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

    uint16_t dig_H1;
    int16_t dig_H2;
    int16_t dig_H3;
    int16_t dig_H4;
    int16_t dig_H5;
    int16_t dig_H6;

    int32_t t_fine; // обновляется при расчете T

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
    cal->dig_P2 = (uint16_t)(p1[9] << 8 | p1[8]);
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

    cal->dig_H4 = (uint16_t)(((int8_t)p2[3] << 4 | (p2[4] & 0x0f)));
    cal->dig_H4 = (uint16_t)(((int8_t)p2[5] << 4 | (p2[4] >> 4)));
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
    return T;
}

// Возвращает давлениеа в Паскалях, но с оговорками
// Чтобы получить целые Паскали необходимо разделить результат на 256
// Por ejemplo: 25907200 / 256 = 101200 Па = 1012 гПа
uint32_t bme280_compensate_P(bme280_calib_data_t *cal, int32_t adc_P)
{
    int64_t var1, var2, p, pp;
    var1 = ((int64_t)cal->t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)cal->dig_P6;
    var2 += ((var1 * (int64_t)cal->dig_P5) << 17);
    var2 += (((int64_t)cal->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)cal->dig_P3) >> 8) +
           ((var1 * (int64_t)cal->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)cal->dig_P1) >> 33;

    if (var1 == 0)
    {
        return 0; // при поврежденных калибровках предотвращаем креш при делении на ноль
    }
    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    pp = p >> 13;
    var1 = (((int64_t)cal->dig_P9) * pp * pp) >> 25;
    p = ((p + var1 + var2) >> 8) + (((int64_t)cal->dig_P7) << 4);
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
    uint8_t calib_part1[26];
    uint8_t calib_part2[7];

    if (bme280_packet_read(REG_CALIB_0, calib_part1, REG_CALIB_25 - REG_CALIB_0) != ESP_OK)
    {
        ESP_LOGI(TAG, "Cannot load calibrated daata. part 1.");
    }
    if (bme280_packet_read(REG_CALIB_26, calib_part1, REG_CALIB_41 - REG_CALIB_26) != ESP_OK)
    {
        ESP_LOGI(TAG, "Cannot load calibrated daata. part 2.");
    }
    else
    {
        // перегрузка сырых калибровочных данных в структуру
        bme280_parse_calibration_data(&calibration_data, calib_part1, calib_part2);
    }

    // 5. Настройка коэффициентов усреднения для измеряемых параметров
    if (bme280_write_reg(REG_CTRL_NUM, 0x01) != ESP_OK)
    { // Hx1
        ESP_LOGE(TAG, "Cannot set up Humidity parameter");
        return ESP_ERR_BME280_NOT_INITIALIZED;
    }
    else
    {
        // теперь устанавливаем параметры температцры и давления
        if (bme280_write_reg(REG_CTRL_MEAS, 0x27) != ESP_OK)
        { // Tx1, Px1, Normal mode
            ESP_LOGE(TAG, "Cannot set up Remperature and Pressure parameters");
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

    // считываем данные из сенсора
    uint8_t raw[8] = {0};
    if (bme280_packet_read(REG_PRESS_MSB, raw, 8) != ESP_OK)
    {
        reading->valid = 0;
        reading->error = ESP_ERR_BME280_READ_ERROR;
        return;
    }

    // извлекаем параметры из пришедщего пакета
    int32_t adc_P = ((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | (raw[2] >> 4);
    int32_t adc_T = ((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | (raw[5] >> 4);
    int32_t adc_H = ((uint32_t)raw[6] << 8) | (uint32_t)raw[7];

    // расчет компенсаторных поправок сырого вывода из кристалла
    int32_t temp_c100 = bme280_compensate_T(&calibration_data, adc_T);
    uint32_t press_q24 = bme280_compensate_P(&calibration_data, adc_P);
    uint32_t hum_q22 = bme280_compensate_H(&calibration_data, adc_H);

    // Конвертация в нормлаьные единицы
    uint32_t press_pa = press_q24 >> 8;            // переаод авления в паскали
    uint32_t press_nmg = (press_pa * 100) / 13332; // кузявные мм.рт.ст.
    uint32_t hum_x100 = (hum_q22 * 100) >> 10;     // вланость в сотых долях процента

    ESP_LOGI(TAG, "T: %ld.%02ld C | P: %lu Па (%lu мм,рт.ст.) | H: %lu.%02lu %%",
             temp_c100 / 100, labs(temp_c100 % 100),
             press_pa, press_nmg,
             hum_x100 / 100, hum_x100 % 100);

    // формируем пакет для обработки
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
