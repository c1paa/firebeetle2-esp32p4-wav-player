// AVCL: the AIVIS board <-> host protocol (the same as the ESP-IDF firmware, aivis-capturesys docs/protocol.md).
// Board -> host: binary packets "AVCL" + type + flags + seq + length + crc32 + payload.
// Host -> board: one text command per line, optionally "#<id> " in front (the id comes back in the REPLY).
// Transport: two channels, USB (Serial = the board's USB-Serial-JTAG) and TCP over Wi-Fi (net.cpp).
//   * an answer goes to the channel the command came from; INFO and LOG go to both;
//   * a button press goes to ONE channel, the primary (avclPrimary): with USB and Wi-Fi to the same computer
//     one press started two reads (failure review 29.11);
//   * a channel is "alive" while its host sends something: TCP within 15 s (Camera Lab asks for preview every 3 s,
//     the phone pings every 5 s), USB within 10 s. USB is written only while alive or when there is no TCP at all
//     (a monitor that only listens still sees the log), so a USB host that stopped reading cannot slow Wi-Fi down.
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

enum : uint8_t { AVCL_USB = 1, AVCL_TCP = 2, AVCL_ALL = 3 };

void avclBegin();                                   // Serial, CRC table, ESP_LOG -> LOG packets
uint32_t avclCrc32(uint32_t crc, const void *data, size_t n);
void avclSendTo(uint8_t ch, AvclType type, const void *a, size_t na, const void *b = nullptr, size_t nb = 0,
                const void *c = nullptr, size_t nc = 0);
inline void avclSend(AvclType type, const void *a, size_t na, const void *b = nullptr, size_t nb = 0,
                     const void *c = nullptr, size_t nc = 0) {
  avclSendTo(AVCL_ALL, type, a, na, b, nb, c, nc);
}
void avclSendJson(AvclType type, const String &json, uint8_t ch = AVCL_ALL);
void avclSendFrame(AvclType type, const String &metaJson, const uint8_t *image, size_t n, uint8_t ch = AVCL_ALL);
// Never blocks the caller (a frame may hold the link for seconds): queued, sent by the sender task. For button
// presses and answers from the reading tasks. Up to 236 bytes; false if the queue is full.
bool avclPost(AvclType type, const String &json, uint8_t ch = AVCL_ALL);
void avclLog(const char *fmt, ...);                 // a LOG packet (printf style), queued
void avclReply(const String &cmd, bool ok, const String &msg, const String &id, uint8_t ch = AVCL_ALL);
bool avclReadLine(String &line, uint8_t &ch);       // one command line from a host, if complete
String jsonEscape(const String &s);

// a handler called by the reading tasks for every line before it is queued; true = handled (not queued)
typedef bool (*AvclFastHandler)(const String &line, uint8_t ch);
void avclSetFastHandler(AvclFastHandler h);

// channel health
uint32_t avclSinceRx(uint8_t ch);                   // ms since the host on that channel sent a byte (big if never)
bool avclHostAlive(uint8_t ch);
uint8_t avclPrimary();                              // AVCL_TCP if alive, else AVCL_USB if alive, else 0

// TCP channel (net.cpp): packets also go to this socket; bytes read from it are fed as command lines
void avclAttachSocket(int fd);        // packets go there from now on (the caller owns and closes the socket)
void avclDetachSocket(int fd);        // no more packets there (shut down)
bool avclSocketUp(int fd);            // false after a failed send shut it down
void avclFeedRemote(const uint8_t *data, size_t n);

extern uint32_t s_usbUs, s_tcpUs;     // time spent writing to each channel (snap reports it)
