## Компонент для работы с сенсором BME280

- интерфейс i2C 
- PartID 0x76. (BME280.h)

## Программный интерфейс

### Cтруктура данных, генерируемая компонентом 

typedef struct
{
    bool valid;           // true, если данные считаны корректно
    esp_err_t error;      // ESP_OK или причина ошибки
    float temperature;    // температура (-273, если нет данных)
    float humidity;       // влажность, (-1, если нет данных)
    int64_t timestamp_us; // метка времени последнего образца
} bme280_reading_t;

### Функции API компонента

// Возвращает ESP_OK при обнаружении ченсора bme280, иначе — ESP_ERR_BME280_NOT_FOUND
esp_err_t bme280_init(i2c_master_bus_handle_t bus_handle);

// Программный сброс сенсора, в соответствии с документацией Bosh пишем
// хардкорное значение
void bme280_reset();

// Заполняет reading. Если данных нет — valid = false, error = ESP_ERR_BME280_FIFO_EMPTY
void bme280_get_reading(pulseoximeter_reading_t *reading);

### Коды ошибок

ESP_ERR_BME280_NOT_FOUND          сенсор не отвечает / неверный PART_ID
ESP_ERR_BME280_FIFO_EMPTY         в FIFO пока нет данных
ESP_ERR_BME280_NOT_INITIALIZED    init() не вызывался
   