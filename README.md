# FireBeetle 2 ESP32-P4 — WAV-плеер и Wi-Fi

Проект на PlatformIO + Arduino core 3.x для платы
[DFRobot FireBeetle 2 ESP32-P4](https://wiki.dfrobot.com/SKU_DFR1172_FireBeetle_2_Board_ESP32_P4)
(платформа [pioarduino](https://github.com/pioarduino/platform-espressif32): официальная
платформа PlatformIO ESP32-P4 не поддерживает).

Что есть в проекте:

- WAV-плеер: файлы лежат во флеш-памяти (LittleFS), играют через I2S-усилитель MAX98357A, треком управляем командами из монитора порта.
- Тест Wi-Fi: сканирование сетей через сопроцессор ESP32-C6 на плате.

## Оглавление

- [Звук: подключение, файлы, команды](docs/audio.md)
- [Wi-Fi: как это устроено, тест, подключение к сети](docs/wifi.md)
- [Камера: Raspberry Pi Camera Module 3 (IMX708) через CSI](docs/camera.md)
- [Плата](#плата)

## Быстрый старт

```bash
pio run -t upload
```

```bash
pio run -t uploadfs
```

```bash
pio device monitor
```

1. Первая команда прошивает программу (плеер).
2. Вторая заливает файлы из `data/` во флеш (LittleFS).
3. Третья открывает монитор порта: там список треков и ввод команд.

Подробности (подключение усилителя, конвертация звука, команды) в [docs/audio.md](docs/audio.md).

## Структура проекта

| Путь | Что это |
|---|---|
| `src/main.cpp` | прошивка плеера |
| `examples/wifi_scan/wifi_scan.cpp` | тест Wi-Fi (отдельное окружение `wifi_scan`) |
| `examples/camera_test/camera_test.cpp` | тест камеры MIPI-CSI (отдельное окружение `camera_test`) |
| `data/` | файлы для LittleFS (звуки) |
| `partitions.csv` | таблица разделов: 2 МБ программа, ~14 МБ файлы |
| `platformio.ini` | настройки сборки и монитора |
| `docs/` | документация |

## Плата

| Параметр | Значение |
|---|---|
| Чип | ESP32-P4 rev v1.3 (инженерная, 360 МГц), в PlatformIO `board = esp32-p4`. Если в мониторе `revision v3.x`, поставь `esp32-p4_r3` |
| Память | 16 МБ flash, 32 МБ PSRAM |
| USB | USB-C через USB-Serial/JTAG |
| Светодиод | GPIO3 |
| Кнопка BOOT | GPIO35 |
| PDM-микрофон | CLK GPIO12, DATA GPIO9 |
| I2C | SDA GPIO7, SCL GPIO8 |
| SD-карта | GPIO39–45 |
| Wi-Fi / Bluetooth | через ESP32-C6 на плате, см. [docs/wifi.md](docs/wifi.md) |
| Камера | разъём J1 «CSI» (15 pin, как у Raspberry Pi 4B), см. [docs/camera.md](docs/camera.md) |
| Дисплей | разъём J2 «DSI» (MIPI-DSI) |

Разъём P1: RST, 3V3, GND x3, IO28/SCK, IO29/MOSI, IO30/MISO, IO8/SCL, IO7/SDA,
GPIO48, GPIO49, GPIO50, GPIO52, GPIO4, GPIO5, D1 (TX = GPIO37), D0 (RX = GPIO38).

Разъём P2: GPIO31, GPIO34, IO35, IO36, IO20/A0, IO21/A1, IO22/A2, IO23/A3,
IO51/A4, IO33/I3C_SDA, IO32/I3C_SCL, GND, 3V3, VCC_5V.

### Заметки по работе с платой

- В `platformio.ini` у монитора `monitor_dtr = 0` и `monitor_rts = 0`.
- При открытии монитора плата перезагружается, а USB переподключается после старта программы. Это нормально.
- Иногда сразу после `load:0x4ff33ce0` при сбросе ROM пишет `Guru Meditation`. Плата обычно сама восстанавливается, если нет, нажми RST.
- Если прошивка не заливается: зажми BOOT, нажми RST, отпусти BOOT, повтори загрузку.
