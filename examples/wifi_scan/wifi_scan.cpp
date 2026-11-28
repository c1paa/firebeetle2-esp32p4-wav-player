// Тест Wi-Fi на FireBeetle 2 ESP32-P4.
// У ESP32-P4 нет своего радио: Wi-Fi/Bluetooth даёт сопроцессор ESP32-C6,
// подключённый по SDIO (GPIO14-19, сброс C6 = GPIO54). Arduino core общается
// с ним через ESP-Hosted, а снаружи это обычная библиотека WiFi.h.
//
// Сборка и прошивка этого примера:  pio run -e wifi_scan -t upload

#include <Arduino.h>
#include <WiFi.h>
#include "esp32-hal-hosted.h"

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== Wi-Fi scan test ===");

  WiFi.mode(WIFI_STA);  // здесь поднимается связь с ESP32-C6

  uint32_t a, b, c;
  hostedGetHostVersion(&a, &b, &c);
  Serial.printf("ESP-Hosted host (P4):  %lu.%lu.%lu\n", a, b, c);
  hostedGetSlaveVersion(&a, &b, &c);
  Serial.printf("ESP-Hosted slave (C6): %lu.%lu.%lu  target=%s\n", a, b, c,
                hostedGetSlaveTargetName());
  if (hostedHasUpdate()) Serial.printf("Есть обновление прошивки C6: %s\n", hostedGetUpdateURL());
  Serial.printf("MAC: %s\n", WiFi.macAddress().c_str());
}

void loop() {
  Serial.println("Сканирую...");
  int n = WiFi.scanNetworks();
  if (n < 0) Serial.printf("Ошибка сканирования: %d\n", n);
  for (int i = 0; i < n; i++)
    Serial.printf("  %2d. %-32s %4d dBm  ch %2d  %s\n", i + 1, WiFi.SSID(i).c_str(),
                  WiFi.RSSI(i), WiFi.channel(i),
                  WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "открытая" : "");
  WiFi.scanDelete();
  delay(10000);
}
