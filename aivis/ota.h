// Firmware update over the AVCL link (Wi-Fi or USB), from Camera Lab: `python3 tools/board.py ota firmware.bin`
// or `pio run -e aivis_wifi -t upload` (aivis-capturesys capturesys/device/p4ota.py is the host side).
//
//   ota                                state: running slot, version, whether the image is still on trial
//   ota begin <size> <sha256 hex>      start writing the other app slot (erased as it is written)
//   ota data <offset> <base64>         up to 720 bytes; must follow the previous piece exactly
//   ota end                            check size + SHA-256 + the image itself, make it the boot slot, restart
//   ota abort                          drop the upload (the running firmware stays)
// Answers: EVENT {"event":"ota","stage":"begin"|"data"|"done"|"refused","ok":..,"off":..,"pct":..,"msg":..};
// every piece is acknowledged with its end offset, the host keeps a few pieces in flight.
//
// Trial boot (the bootloader's rollback, on in the Arduino core): the new firmware runs "pending" until a host
// says hello (it proves the link works). No host within 120 s, or a crash before: the bootloader goes back to the
// previous firmware at the next start.
#pragma once
#include <Arduino.h>

void otaBegin();                         // at start: trial boot timer, the running slot in the log
void otaHostSeen();                      // a host said hello: a firmware on trial is kept
bool otaLine(const String &line);        // "ota ..." lines (from the reading tasks); true if it was one
bool otaAvailable();                     // there is a second app slot (feature "ota")
String otaStateJson();
