// AVCL: the AIVIS board <-> host protocol (the same as the ESP-IDF firmware, aivis-capturesys docs/protocol.md).
// Board -> host: binary packets "AVCL" + type + flags + seq + length + crc32 + payload.
// Host -> board: one text command per line, optionally "#<id> " in front (the id comes back in the REPLY).
// Transport: USB (Serial = the board's USB-Serial-JTAG) and TCP over Wi-Fi (net.cpp); every packet goes to both.
#pragma once
#include <Arduino.h>

enum AvclType : uint8_t {
  AVCL_INFO = 1,
  AVCL_FRAME = 2,
  AVCL_LOG = 3,
  AVCL_REPLY = 4,
  AVCL_STATE = 5,
  AVCL_RAW = 6,
  AVCL_EVENT = 7,
  AVCL_AUDIO = 8,
};

void avclBegin();                                   // Serial, CRC table, ESP_LOG -> LOG packets
uint32_t avclCrc32(uint32_t crc, const void *data, size_t n);
void avclSend(AvclType type, const void *a, size_t na, const void *b = nullptr, size_t nb = 0,
              const void *c = nullptr, size_t nc = 0);
void avclSendJson(AvclType type, const String &json);
void avclSendFrame(AvclType type, const String &metaJson, const uint8_t *image, size_t n);  // FRAME / RAW / AUDIO
void avclLog(const char *fmt, ...);                 // a LOG packet (printf style)
void avclReply(const String &cmd, bool ok, const String &msg, const String &id);
bool avclReadLine(String &line);                    // one command line from the host, if complete
// a handler called by the reading task for every line before it is queued; true = handled (not queued)
typedef bool (*AvclFastHandler)(const String &line);
void avclSetFastHandler(AvclFastHandler h);

// TCP channel (net.cpp): packets also go to this socket; bytes read from it are fed as command lines
void avclAttachSocket(int fd);        // packets go there from now on (the caller owns and closes the socket)
void avclDetachSocket(int fd);        // no more packets there (shut down)
bool avclSocketUp(int fd);            // false after a failed send shut it down
void avclFeedRemote(const uint8_t *data, size_t n);
String jsonEscape(const String &s);
