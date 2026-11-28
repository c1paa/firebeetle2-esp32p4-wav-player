# Wi-Fi на FireBeetle 2 ESP32-P4

## 1. Как это устроено

У ESP32-P4 нет собственного радио. Wi-Fi 6 и Bluetooth даёт сопроцессор ESP32-C6, распаянный на плате и подключённый к P4 по SDIO. Обмен идёт по протоколу ESP-Hosted.

| Сигнал | GPIO на P4 |
|---|---|
| SDIO D0 | 14 |
| SDIO D1 | 15 |
| SDIO D2 | 16 |
| SDIO D3 | 17 |
| SDIO CLK | 18 |
| SDIO CMD | 19 |
| Сброс/EN C6 | 54 |
| Wakeup C6 | 6 |

GPIO14–19 и 54 нельзя использовать под другие задачи.

В Arduino ничего настраивать не нужно: пины по умолчанию в ядре уже совпадают с этой платой. Достаточно `#include <WiFi.h>`.

Проверено на этой плате: прошивка C6 рабочая, сканирование нашло сети (2,4 ГГц, каналы 1, 5, 11).

## 2. Тест: сканирование сетей

Пример `examples/wifi_scan/wifi_scan.cpp` собирается отдельным окружением `wifi_scan` в `platformio.ini`:

```ini
[platformio]
default_envs = firebeetle2_esp32p4

[env:wifi_scan]
extends = env:firebeetle2_esp32p4
build_src_filter = -<*> +<../examples/wifi_scan/>
```

Прошить и смотреть вывод:

```bash
pio run -e wifi_scan -t upload
```

```bash
pio device monitor
```

Пример печатает версии ESP-Hosted (host на P4 и slave на C6, имя чипа C6, наличие обновления), MAC-адрес и каждые 10 секунд список найденных сетей: имя, уровень сигнала, канал, пометка открытой сети.

Прошивка примера заменяет плеер. Вернуть плеер:

```bash
pio run -t upload
```

Файлы в LittleFS сохраняются: разметка та же, а `uploadfs` не выполнялся.

## 3. Подключение к сети

```cpp
#include <WiFi.h>
void setup() {
  Serial.begin(115200);
  WiFi.begin("имя_сети", "пароль");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nПодключено, IP: %s\n", WiFi.localIP().toString().c_str());
}
void loop() {}
```

Дальше всё как на обычном ESP32: `NetworkClient`, `HTTPClient`, `WebServer`, MQTT и так далее. Работает только 2,4 ГГц, как и у C6.

### Пароли не в git

Не коммить пароли в репозиторий. Вынеси их в `include/secrets.h` (этот файл добавлен в `.gitignore`):

```cpp
#pragma once
#define WIFI_SSID "имя_сети"
#define WIFI_PASS "пароль"
```

В скетче:

```cpp
#include "secrets.h"
// ...
WiFi.begin(WIFI_SSID, WIFI_PASS);
```

## 4. Свой Wi-Fi скетч как отдельное окружение

1. Положи файл в `examples/мой_скетч/мой_скетч.cpp`.
2. Добавь в `platformio.ini`:

```ini
[env:my_wifi]
extends = env:firebeetle2_esp32p4
build_src_filter = -<*> +<../examples/my_wifi/>
```

3. Собери и прошей:

```bash
pio run -e my_wifi -t upload
```

Имя окружения и папки должны совпадать с тем, что в `build_src_filter`. Обычный `pio run -t upload` по-прежнему собирает плеер (`default_envs`).

## 5. Если C6 не отвечает

Признаки: в мониторе ошибки вроде `sdmmc_io_send_op_cond ... 0x107`, версия slave `0.0.0`, сканирование не работает. Причина: прошивка C6 отсутствует или повреждена.

Что делать: перепрошить C6 через USB-TTL по [инструкции DFRobot](https://wiki.dfrobot.com/dfr1172/docs/21646).

Предупреждение (со слов пользователей форума DFRobot, не проверено мной): на картинке подключения в вики могут быть перепутаны GND и IO9/BOOT, а 5 В выведено на неподключённый (NC) контакт. Сверяйся с принципиальной схемой.

Когда C6 заработает, его прошивку можно обновлять по Wi-Fi: в Arduino core есть пример ESP-Hosted OTA (библиотека `ESP_HostedOTA`, функция `updateEspHostedSlave()`).

## 6. Источники

- [Вики DFRobot FireBeetle 2 ESP32-P4](https://wiki.dfrobot.com/SKU_DFR1172_FireBeetle_2_Board_ESP32_P4)
- [Принципиальная схема (PDF)](https://dfimg.dfrobot.com/wiki/21103/DFR1172_firebeetle-esp32-p4r32-development-board_schematics_V1.0.pdf)
- [Тема на форуме DFRobot](https://www.dfrobot.com/forum/topic/400107)
