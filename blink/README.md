## Индникаторы на LED

1. Встроенный светодиод на плате GPIO 2 
морганет в процессе установки соединения с удаленным сервером. Светится (синий) при установленном 
WIFI соединнии
2. Внешний светодиод GPIO16. подключается через резистор 330-470 Ом. Моргает оговоренное колличество раз при ошибках установления WIFI подключения. 

## Установка и настройка нескольких i2C устройств на одной шине

Для нормальной работы шины i2C должны быть установлены резисторы подтяжки между VIN (3.3 V) и шинами 
SCL и SDA. Диапазон номиналов резисторов обычно составляет от 2.2 КОМ до 10 КОм. Эти реисторы необходимо предусматривать при проектировании платы с устройствами, подключаемыми по шине i2C. 

Как правило, модули, предназначенные для ESP32 или Arduino, уже соержат необходимые резисторы. поэтому нет необходимости устанавливать дополнительные. И это отлично работает, пока подключено только одно устройство. Однако, если подключается одновременно несколько модулей, то резисторы на отдельных можулях оказываются подключенными в параллель, что уменьшает общее сопротивление и увеличивает ток. Минимальное значение общего сопротивления потяжеи не дорлно быть меньше 2 КОм. 

### Как проверить и что делать?

- необходимо проверить наличие резистора подтяжки на модуле. Для этого нужно мультиметром измерить сопротивление между выводами VIN и SCL, а также между VIN и SDA. "nnj b tcnm yjvbyfk htpbcnjhf gjlnz;rb

- необходимо рассчитать общее эквивалентное сопротивление всех установленных модулей. Все реисторы подтяжки оказываются включенными параллельно, и с помощью закона святого Ома рассчитываем эффективное сопротивление. 

- если резисторов подтяжки не обевружено, необъодимо добавить на плату собственные, номинадом от 4.7 КОМ до 10 КОм. В отдельных случаях можно уменьшить номинал до 2 КОМ

- если эквиваленное оспротивление меньше 1.5 КОи i2C работать не будет! Необходимо заняться радиошаманством, найти и выпаять пару резисторов с одного или нескольких модулей. 

## Как это устроено в проекте Dushnila

В используемых мною модулях GY-MAX30102, SCD40 и BME-280 номиналы резисторов составляют 10 КОм, однако, при сборке собственных устройств необходимо проверять сопротивление для каждой партии устройств! Разные производители - разные схемотехнические решения.

В результате эквивалентное сопротивление подтяжки составляет 3.3 KOm, что укладывается в допустимый диапазон. 


| Supported Targets | ESP32 | ESP32-C2 | ESP32-C3 | ESP32-C5 | ESP32-C6 | ESP32-C61 | ESP32-H2 | ESP32-H21 | ESP32-H4 | ESP32-P4 | ESP32-S2 | ESP32-S3 | ESP32-S31 |
| ----------------- | ----- | -------- | -------- | -------- | -------- | --------- | -------- | --------- | -------- | -------- | -------- | -------- | --------- |

# Blink Example

(See the README.md file in the upper level 'examples' directory for more information about examples.)

This example demonstrates how to blink a LED by using the GPIO driver or using the [led_strip](https://components.espressif.com/component/espressif/led_strip) library if the LED is addressable e.g. [WS2812](https://cdn-shop.adafruit.com/datasheets/WS2812B.pdf). The `led_strip` library is installed via [component manager](main/idf_component.yml).

## How to Use Example

Before project configuration and build, be sure to set the correct chip target using `idf.py set-target <chip_name>`.

### Hardware Required

* A development board with normal LED or addressable LED on-board (e.g., ESP32-S3-DevKitC, ESP32-C6-DevKitC etc.)
* A USB cable for Power supply and programming

See [Development Boards](https://www.espressif.com/en/products/devkits) for more information about it.

### Configure the Project

Open the project configuration menu (`idf.py menuconfig`).

In the `Example Configuration` menu:

* Select the LED type in the `Blink LED type` option.
  * Use `GPIO` for regular LED
  * Use `LED strip` for addressable LED
* If the LED type is `LED strip`, select the backend peripheral
  * `RMT` is only available for ESP targets with RMT peripheral supported
  * `SPI` is available for all ESP targets
* Set the GPIO number used for the signal in the `Blink GPIO number` option.
* Set the blinking period in the `Blink period in ms` option.

### Build and Flash

Run `idf.py -p PORT flash monitor` to build, flash and monitor the project.

(To exit the serial monitor, type ``Ctrl-]``.)

See the [Getting Started Guide](https://docs.espressif.com/projects/esp-idf/en/latest/get-started/index.html) for full steps to configure and use ESP-IDF to build projects.

## Example Output

As you run the example, you will see the LED blinking, according to the previously defined period. For the addressable LED, you can also change the LED color by setting the `led_strip_set_pixel(led_strip, 0, 16, 16, 16);` (LED Strip, Pixel Number, Red, Green, Blue) with values from 0 to 255 in the [source file](main/blink_example_main.c).

```text
I (315) example: Example configured to blink addressable LED!
I (325) example: Turning the LED OFF!
I (1325) example: Turning the LED ON!
I (2325) example: Turning the LED OFF!
I (3325) example: Turning the LED ON!
I (4325) example: Turning the LED OFF!
I (5325) example: Turning the LED ON!
I (6325) example: Turning the LED OFF!
I (7325) example: Turning the LED ON!
I (8325) example: Turning the LED OFF!
```

Note: The color order could be different according to the LED model.

The pixel number indicates the pixel position in the LED strip. For a single LED, use 0.

## Troubleshooting

* If the LED isn't blinking, check the GPIO or the LED type selection in the `Example Configuration` menu.

For any technical queries, please open an [issue](https://github.com/espressif/esp-idf/issues) on GitHub. We will get back to you soon.
