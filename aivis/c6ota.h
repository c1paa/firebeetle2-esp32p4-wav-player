// Update of the ESP32-C6 Wi-Fi co-processor through the P4 (c6ota.cpp), from Camera Lab.
#pragma once
#include <Arduino.h>

bool c6otaLine(const String &line);  // "c6ota ..." lines (from the reading tasks); true if it was one
String c6VersionJson();              // {"c6":"x.y.z","host":"x.y.z","match":bool} (0.0.0 = the C6 did not answer)
