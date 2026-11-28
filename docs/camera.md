# Камера: Raspberry Pi Camera Module 3 (IMX708)

Как подключить камеру Raspberry Pi к FireBeetle 2 ESP32-P4 и что с ней можно сделать.

> **Статус:** пример собирается, но **на плате с камерой ещё не проверялся**.
> Ниже помечено, что проверено, а что пока предположение.

## Коротко

- Камера подключается в разъём **J1 «CSI»**. **J2 «DSI» — это выход на дисплей**, камера туда не подходит.
- Сенсор Camera Module 3 — **Sony IMX708**. Официальный драйвер Espressif его **не** поддерживает,
  но есть сторонний драйвер `mushbraindave/esp_cam_sensor_imx`, и он **уже собран в Arduino-ядре**, которое использует проект.
- В Arduino кадры получать можно, но **без автоэкспозиции, баланса белого и автофокуса**.
  Для нормальной картинки нужен ESP-IDF.

## Поддержка IMX708

| Что | Статус | Как проверено |
|---|---|---|
| IMX708 в официальном `espressif/esp_cam_sensor` | нет (есть OV5647, SC2336, OV5640, OV2710 и др.) | реестр компонентов Espressif |
| Сторонний драйвер `mushbraindave/esp_cam_sensor_imx` (IMX708, IMX219) | есть: стрим, ISP, автофокус, H.264. Автор тестировал **только** на Waveshare ESP32-P4-WIFI6, ESP-IDF 5.4 | страница компонента |
| Этот драйвер в Arduino-ядре проекта | **да**: v0.4.0, `CONFIG_CAMERA_IMX708=y`, режим по умолчанию 1920×1080 RAW10. **Поправка 28.11 (проверено на плате):** автоопределение его не находит — список камер `esp_video_init` собран без него; прошивка AIVIS ищет IMX708 сама (`aivis/camera.cpp`, docs/aivis.md) | поиск по `~/.platformio/packages/framework-arduinoespressif32-libs/esp32p4_es` |
| Настройки ISP для IMX708 (AE/AWB) в Arduino-сборке | **нет** (есть только для OV5647, SC2336, OV2710, OS02N10, IMX500 и др.) | `strings` по библиотекам |
| Автофокус (мотор DW9807) в Arduino-сборке | **выключен** (`CONFIG_CAM_MOTOR_DW9807 is not set`), объектив в положении покоя | sdkconfig ядра |

Ограничения драйвера: ширина кадра не больше 1920; маленькие разрешения — это обрезка центра,
а не масштабирование; режим меняется только до старта стрима.

## Подключение

| Что | Значение |
|---|---|
| Разъём на плате | **J1 «CSI»**, 15 pin, шаг 1 мм, 2 линии данных, распиновка как у Raspberry Pi 4B |
| Шлейф | обычный 15-pin ↔ 15-pin, шаг 1 мм (тот, что идёт с камерой для Pi 4). Узкий 22-pin шлейф от Pi 5 **не подходит** |
| Ориентация (гайд DFRobot) | серебристые контакты — к контактам разъёма, синяя полоска — к чёрной защёлке |
| I2C камеры (SCCB) | SCL = GPIO8, SDA = GPIO7 (подтяжки 2,2 кОм на плате) |
| Питание камеры | 3V3 с платы через разъём |
| CAM_IO0 | подтянут 10 кОм к 3V3 — камера должна включаться сама (*предположение*) |

Порядок: отключи питание платы → подними защёлку J1 → вставь шлейф до упора → защёлкни.

Конфликтов с остальным проектом нет: звук на GPIO48/49/50, Wi-Fi (SDIO) на GPIO14–19 и 54.
GPIO7/8 — общая шина I2C, на ней могут быть и другие устройства.

## Вариант A: Arduino / PlatformIO (быстрая проверка)

В проекте есть тест [examples/camera_test/camera_test.cpp](../examples/camera_test/camera_test.cpp) —
это без изменений пример `ESP_Video/examples/mipi_csi_camera` из Arduino-ядра. В нём уже стоят
пины этой платы (I2C 0, SCL 8, SDA 7). Он находит сенсор, запускает стрим RGB565 и печатает каждый кадр.

```bash
pio run -e camera_test -t upload
```

```bash
pio device monitor
```

Ожидается: в логе определяется IMX708, потом строки вида
`captured buffer: ... format: RGB565 width: 1920 height: 1080`. Если они идут — связь по CSI работает.

Что важно знать:
- картинка, скорее всего, будет тёмной или с неправильными цветами и не в фокусе — нет AE/AWB/AF;
- кадр RGB565 1080p — около 4 МБ; в 32 МБ PSRAM помещается, но передавать такие кадры наружу тяжело;
- DFRobot пишет, что расширенные функции MIPI-CSI официально работают в ESP-IDF; Arduino-путь основан на том, что найдено в ядре;
- тест заменяет на плате плеер. Вернуть плеер: `pio run -t upload` (WAV-файлы во флеше остаются).

## Вариант B: ESP-IDF (полноценно: AE/AWB, автофокус, JPEG, H.264, стрим по Wi-Fi)

У драйвера есть готовые примеры:

| Пример | Что делает |
|---|---|
| `imx708_capture` | захват кадров — начать с него |
| `imx708_snapshot` | снимок в JPEG |
| `imx708_wifi_snapshot` | веб-сервер, `GET /snapshot.jpg` |
| `imx708_wifi_video` | видео 1080p H.264 в браузере |

Нужен установленный ESP-IDF (`idf.py`). Создать проект из примера:

```bash
idf.py create-project-from-example "mushbraindave/esp_cam_sensor_imx=0.4.0:imx708_capture"
```

```bash
cd imx708_capture && idf.py set-target esp32p4 && idf.py menuconfig
```

В menuconfig:
- **ревизия чипа:** у этой платы P4 **v1.3**, нужно `CONFIG_ESP32P4_SELECTS_REV_LESS_V3=y`.
  В ESP-IDF 5.5.3+ и 6.0 по умолчанию выбрана v3.x, и такая прошивка на v1.3 не запустится;
- **пины SCCB:** проверить SCL = 8, SDA = 7 (пример настроен под Waveshare — *не проверено*);
- **автофокус:** включить мотор DW9807 (Camera Motor).

```bash
idf.py build flash monitor
```

Замечания:
- питание MIPI PHY: в гайде DFRobot для ESP-IDF используется LDO канал 3 на 2,5 В; как это задано в примере IMX708 — *не проверено*;
- драйвер тестировался на одной плате; для ESP-IDF ниже 5.4.4 нужен обходной путь для AF (в примерах он есть);
- у IMX219 часть режимов требует чип rev v3.0 — на v1.3 возможны сюрпризы и с ISP для IMX708 (*предположение*);
- PlatformIO с `framework = espidf` тоже возможен, но пример проще собрать в чистом ESP-IDF.

## Если IMX708 не заведётся

Самый надёжный запасной вариант — модуль на **OV5647** («Raspberry Pi Camera v1.3» и клоны):
дешёвый, тот же 15-pin разъём, официально поддерживается Espressif, настройки ISP для него уже
есть в Arduino-сборке, DFRobot использует именно его. SC2336 тоже поддерживается, но такие модули
часто под разъём плат Espressif — перед покупкой проверь, что шлейф совместим с Raspberry Pi.

## План действий

1. Подключить Camera Module 3 в J1 по ориентации выше.
2. Запустить `camera_test` (вариант A) и убедиться, что сенсор находится и кадры идут.
3. Для нормальной картинки — ESP-IDF и `imx708_capture`, затем `imx708_wifi_snapshot`.
4. Если не выйдет — взять модуль на OV5647.

## Источники

- [esp_cam_sensor_imx (IMX708/IMX219) — Espressif Component Registry](https://components.espressif.com/components/mushbraindave/esp_cam_sensor_imx)
- [Пример imx708_capture](https://components.espressif.com/components/mushbraindave/esp_cam_sensor_imx/versions/0.4.0/examples/imx708_capture)
- [espressif/esp_cam_sensor — поддерживаемые сенсоры](https://components.espressif.com/components/espressif/esp_cam_sensor)
- [DFRobot Wiki: FireBeetle 2 ESP32-P4 (DFR1172)](https://wiki.dfrobot.com/SKU_DFR1172_FireBeetle_2_Board_ESP32_P4)
- [DFRobot Wiki: набор DFR1237](https://wiki.dfrobot.com/DFR1237)
- [DFRobot Community: CSI-камера Raspberry Pi на FireBeetle 2 ESP32-P4 (ESP-IDF)](https://community.dfrobot.com/makelog-318022.html)
- [Документация камер Raspberry Pi](https://www.raspberrypi.com/documentation/accessories/camera.html)
- [ESP32-P4 chip revision v3.x user guide (Espressif)](https://documentation.espressif.com/esp32-p4-chip-revision-v3.x_user_guide_cn.html)
- [Схема платы V1.0 (PDF)](https://dfimg.dfrobot.com/wiki/21103/DFR1172_firebeetle-esp32-p4r32-development-board_schematics_V1.0.pdf)
