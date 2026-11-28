#include "avcl.h"

#include <stdarg.h>

#include "esp_log.h"
#include "hal/usb_serial_jtag_ll.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"

static SemaphoreHandle_t s_lock;  // one packet at a time (recursive: a LOG from inside a send)
static uint16_t s_seq;
static uint32_t s_crc[256];

uint32_t avclCrc32(uint32_t crc, const void *data, size_t n) {
  const uint8_t *p = (const uint8_t *)data;
  crc = ~crc;
  while (n--) crc = s_crc[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
  return ~crc;
}

// TCP to the phone / Camera Lab, -1 = none. The socket belongs to the network task (net.cpp), which also closes it:
// here it is only shut down (that wakes the task's recv), never closed under its feet.
static int s_sock = -1;

static void dropSock() {
  if (s_sock >= 0) {
    shutdown(s_sock, SHUT_RDWR);
    s_sock = -1;
  }
}

// Every packet goes to every channel: USB (when a host is plugged in) and TCP (when connected), as in the ESP-IDF
// firmware (camlab_link.c). Called with s_lock held.
uint32_t s_usbUs, s_tcpUs;  // time spent writing to each channel (snap reports it)

static void out(const void *data, size_t n) {
  uint32_t t = micros();
  Serial.write((const uint8_t *)data, n);
  s_usbUs += micros() - t;
  if (s_sock < 0) return;
  t = micros();
  struct Acc {
    uint32_t t0;
    ~Acc() { s_tcpUs += micros() - t0; }
  } acc{t};
  const uint8_t *p = (const uint8_t *)data;
  while (n) {
    int k = send(s_sock, p, n, 0);
    if (k <= 0) {  // a send timeout (3 s, net.cpp) or a broken link: drop it, net.cpp connects again
      dropSock();
      return;
    }
    p += k;
    n -= k;
  }
}

void avclAttachSocket(int fd) {
  xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
  dropSock();
  s_sock = fd;
  xSemaphoreGiveRecursive(s_lock);
}

void avclDetachSocket(int fd) {
  xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
  if (s_sock == fd) dropSock();
  xSemaphoreGiveRecursive(s_lock);
}

bool avclSocketUp(int fd) { return fd >= 0 && s_sock == fd; }

void avclSend(AvclType type, const void *a, size_t na, const void *b, size_t nb, const void *c, size_t nc) {
  uint32_t crc = avclCrc32(0, a, na);
  if (nb) crc = avclCrc32(crc, b, nb);
  if (nc) crc = avclCrc32(crc, c, nc);
  uint32_t len = na + nb + nc;
  xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
  uint16_t seq = ++s_seq;
  uint8_t h[16] = {'A', 'V', 'C', 'L', (uint8_t)type, 0, (uint8_t)seq, (uint8_t)(seq >> 8),
                   (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16), (uint8_t)(len >> 24),
                   (uint8_t)crc, (uint8_t)(crc >> 8), (uint8_t)(crc >> 16), (uint8_t)(crc >> 24)};
  out(h, sizeof h);
  if (na) out(a, na);
  if (nb) out(b, nb);
  if (nc) out(c, nc);
  xSemaphoreGiveRecursive(s_lock);
}

void avclSendJson(AvclType type, const String &json) { avclSend(type, json.c_str(), json.length()); }

void avclSendFrame(AvclType type, const String &metaJson, const uint8_t *image, size_t n) {
  uint8_t ml[2] = {(uint8_t)metaJson.length(), (uint8_t)(metaJson.length() >> 8)};
  avclSend(type, ml, 2, metaJson.c_str(), metaJson.length(), image, n);
}

// Log lines never go to USB from the place they were written: a log raised inside the USB driver or by a task
// already in the middle of a packet would wait for itself (28.11: with the host sending "hello" every 0.7 s the
// board stopped answering). They go to a queue (dropped when full, never blocking the writer) and a task sends them.
struct LogMsg {
  uint16_t n;
  char s[238];
};
static QueueHandle_t s_logq;

static void logLine(const char *s, size_t n) {
  while (n && (s[n - 1] == '\n' || s[n - 1] == '\r')) n--;
  if (!n || !s_logq) return;
  LogMsg m;
  m.n = n < sizeof m.s ? n : sizeof m.s;
  memcpy(m.s, s, m.n);
  xQueueSend(s_logq, &m, 0);
}

static void logTask(void *) {
  LogMsg m;
  for (;;)
    if (xQueueReceive(s_logq, &m, portMAX_DELAY) == pdTRUE) avclSend(AVCL_LOG, m.s, m.n);
}

void avclLog(const char *fmt, ...) {
  char buf[238];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (n > 0) logLine(buf, n < (int)sizeof buf ? n : sizeof buf - 1);
}

static int logHook(const char *fmt, va_list ap) {
  char buf[238];
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  if (n > 0) logLine(buf, n < (int)sizeof buf ? n : sizeof buf - 1);
  return n;
}

void avclReply(const String &cmd, bool ok, const String &msg, const String &id) {
  String j = "{\"cmd\":\"" + jsonEscape(cmd) + "\",\"ok\":" + (ok ? "true" : "false") + ",\"msg\":\"" + jsonEscape(msg) +
             "\"";
  if (id.length()) j += ",\"id\":\"" + jsonEscape(id) + "\"";
  j += "}";
  avclSendJson(AVCL_REPLY, j);
}

// Commands are read by their own task: the main loop may be busy for seconds (focus search, a 3-frame burst of
// ~300 KB JPEGs) and if nobody empties the USB input meanwhile, the host's write blocks, the host stops reading,
// and our frame writes time out - a deadlock (28.11, Camera Lab: "Write timeout"). The ESP-IDF firmware read USB
// in its own task for the same reason.
static QueueHandle_t s_lines;
static AvclFastHandler s_fast;

void avclSetFastHandler(AvclFastHandler h) { s_fast = h; }

static void feed(String &buf, char ch) {
  if (ch == '\n' || ch == '\r') {
    if (buf.length()) {
      // speech: ~180 lines a second; the main loop is busy for 0.2 s with every preview JPEG, the queue would
      // overflow and the voice would stutter. Such lines are handled right here, in their order.
      if (s_fast && s_fast(buf)) {
        buf = "";
        return;
      }
      String *l = new String(buf);
      if (xQueueSend(s_lines, &l, 0) != pdTRUE) delete l;  // a flood: drop, never block the reader
      buf = "";
    }
  } else if (buf.length() < 1024) {
    buf += ch;
  }
}

static void rxTask(void *) {
  String buf;
  uint32_t stuckSince = 0;
  for (;;) {
    bool got = false;
    while (Serial.available()) {
      feed(buf, (char)Serial.read());
      got = true;
    }
    // Bytes the host sent before the Arduino USB driver started (the board resets when a host opens the port, and
    // Camera Lab says "hello" right away) stay in the 64-byte USB FIFO: the driver clears the pending interrupt flags
    // at start, so nobody reads them, the FIFO stays full and the host can never send again (28.11: no command was
    // ever answered with Camera Lab; with a late first command everything worked). If the FIFO holds data the
    // driver does not take for 50 ms, read it here. Only until the driver has delivered its first byte: after that it
    // reads by itself, and taking bytes from the FIFO behind its back loses and reorders them (28.11: lines of speech
    // glued together when this ran during the ~43 KB/s speech stream).
    static bool driverAlive = false;
    if (got) driverAlive = true;
    if (got || driverAlive) {
      stuckSince = 0;
    } else if (usb_serial_jtag_ll_rxfifo_data_available()) {
      if (!stuckSince) stuckSince = millis();
      if (millis() - stuckSince > 50) {
        uint8_t b[64];
        int n = usb_serial_jtag_ll_read_rxfifo(b, sizeof b);
        for (int i = 0; i < n; i++) feed(buf, (char)b[i]);
        stuckSince = 0;
      }
    } else {
      stuckSince = 0;
    }
    if (!got) vTaskDelay(pdMS_TO_TICKS(2));  // while data comes, read on without a pause
  }
}

void avclFeedRemote(const uint8_t *data, size_t n) {
  static String buf;  // only the network task calls this
  for (size_t i = 0; i < n; i++) feed(buf, (char)data[i]);
}

bool avclReadLine(String &line) {
  String *l = nullptr;
  if (!s_lines || xQueueReceive(s_lines, &l, 0) != pdTRUE || !l) return false;
  line = *l;
  delete l;
  return true;
}

String jsonEscape(const String &s) {
  String o;
  o.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if ((uint8_t)c < 0x20) {
      char b[8];
      snprintf(b, sizeof b, "\\u%04x", c);
      o += b;
    } else {
      o += c;
    }
  }
  return o;
}

void avclBegin() {
  for (uint32_t i = 0; i < 256; i++) {
    uint32_t c = i;
    for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
    s_crc[i] = c;
  }
  s_lock = xSemaphoreCreateRecursiveMutex();
  Serial.setTxBufferSize(16384);  // a 300 KB JPEG goes out in pieces; bigger buffer, fewer stalls
  // The driver's interrupt drops every byte that does not fit (USB gives it no way to wait): the host sends the
  // first 1.5 s of speech (~65 KB of text) at once, faster than the reading task takes it byte by byte (28.11: with
  // 8 KB, lines of speech were lost and glued together). 32 KB of internal RAM.
  Serial.setRxBufferSize(32768);
  Serial.begin(115200);           // USB-Serial-JTAG: the speed setting does not matter
  // A host that reads slowly must still get whole packets (a cut JPEG fails its CRC); with nobody reading, a
  // write gives up after 100 ms instead of blocking. Frames are only sent when a host asked (credit / snap).
  Serial.setTxTimeoutMs(100);
  s_logq = xQueueCreate(48, sizeof(LogMsg));
  xTaskCreatePinnedToCore(logTask, "avcl_log", 4096, nullptr, 3, nullptr, 0);
  esp_log_set_vprintf(logHook);
  s_lines = xQueueCreate(32, sizeof(String *));
  xTaskCreatePinnedToCore(rxTask, "avcl_rx", 4096, nullptr, 6, nullptr, 0);
}
