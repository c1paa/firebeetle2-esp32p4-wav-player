// Update of the Wi-Fi co-processor (ESP32-C6, ESP-Hosted slave) through the P4, from Camera Lab ("⬆ Прошить Wi-Fi
// (C6)", aivis-capturesys capturesys/device/c6ota.py - the same protocol as the ESP-IDF firmware's camlab_c6ota.c):
//
//   c6ota begin <size> <sha256 hex>
//   c6ota data <offset> <base64>          (no answer on success; pieces strictly in order)
//   c6ota end [force]
// -> EVENT {"event":"c6ota","stage":"receive"|"check"|"write"|"done"|"refused","ok":..,"pct":..,"msg":..}
//
// Why: the C6 firmware on the board is older than the Arduino core expects (2.13.1): it does not answer the version
// request (+~1 s at every Wi-Fi start), lacks the retries of 2.12.x, and newer requests time out (power research
// 29.11). Nothing reaches the C6 until the whole image is in PSRAM and has passed size, SHA-256 and header checks
// (an ESP32-C6 app image of the esp_hosted "network_adapter" project, unless "force"). Then the P4 writes it through
// the core's ESP-Hosted OTA calls, activates it and restarts (the C6 restarts with the new firmware).
#include "c6ota.h"

#include <SHA2Builder.h>

#include "avcl.h"
#include "esp32-hal-hosted.h"
#include "esp_heap_caps.h"

#define MAX_SIZE 0x1E0000  // the OTA slot of the slave's partition table
#define MIN_SIZE 0x10000
#define CHIP_ID_ESP32C6 13

static uint8_t *s_img;
static uint32_t s_size, s_got, s_lastPct;
static uint8_t s_want[32];
static bool s_active;
static volatile bool s_writing;

static void event(const char *stage, bool ok, const String &msg, int pct = -1) {
  String j = String("{\"event\":\"c6ota\",\"stage\":\"") + stage + "\",\"ok\":" + (ok ? "true" : "false");
  if (pct >= 0) j += String(",\"pct\":") + pct;
  if (msg.length()) j += ",\"msg\":\"" + jsonEscape(msg) + "\"";
  j += "}";
  if (!avclPost(AVCL_EVENT, j)) avclSendJson(AVCL_EVENT, j);  // a long message does not fit the queue
}

static void drop(const char *why) {
  free(s_img);
  s_img = nullptr;
  s_active = false;
  if (why) {
    avclLog("C6: отказ — %s", why);
    event("refused", false, why);
  }
}

static int b64v(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

static int b64decode(const char *in, uint8_t *out, size_t cap) {
  uint32_t acc = 0;
  int bits = 0;
  size_t n = 0;
  for (; *in && *in != '='; in++) {
    int v = b64v(*in);
    if (v < 0) return -1;
    acc = (acc << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (n >= cap) return -1;
      out[n++] = (uint8_t)(acc >> bits);
    }
  }
  return (int)n;
}

static String cstr(const uint8_t *p, size_t n) {
  String s;
  for (size_t i = 0; i < n && p[i]; i++) s += (p[i] >= 0x20 && p[i] < 0x7F) ? (char)p[i] : '?';
  return s;
}

// the same rules as check_image() in capturesys/device/c6ota.py
static const char *checkImage(bool force, String &version) {
  if (s_size < MIN_SIZE) return "образ слишком мал для прошивки C6";
  if (s_img[0] != 0xE9) return "это не образ приложения ESP (нет метки 0xE9)";
  if ((s_img[12] | (s_img[13] << 8)) != CHIP_ID_ESP32C6) return "образ собран не для ESP32-C6";
  const uint8_t *d = s_img + 32;
  if ((d[0] | d[1] << 8 | d[2] << 16 | (uint32_t)d[3] << 24) != 0xABCD5432u) return "в образе нет описания приложения";
  version = cstr(d + 16, 32);
  if (!force && cstr(d + 48, 32) != "network_adapter") return "это не прошивка esp_hosted для C6 (проект не network_adapter)";
  return nullptr;
}

static void writerTask(void *) {
  // the slow part runs here, not in a reading task: writing 1.2 MB to the C6 takes a while
  const uint32_t PIECE = 1400;
  bool ok = hostedBeginUpdate();
  uint32_t last = 0;
  for (uint32_t off = 0; ok && off < s_size; off += PIECE) {
    uint32_t n = s_size - off < PIECE ? s_size - off : PIECE;
    ok = hostedWriteUpdate(s_img + off, n);
    uint32_t pct = (uint64_t)(off + n) * 100 / s_size;
    if (pct >= last + 5) {
      last = pct;
      event("write", true, "", pct);
    }
  }
  ok = ok && hostedEndUpdate();
  if (!ok) {
    avclLog("C6: запись не удалась; старая прошивка C6 остаётся, если запись не дошла до конца");
    event("refused", false, "запись в C6 не удалась (ESP-Hosted)");
    drop(nullptr);
    s_writing = false;
    vTaskDelete(nullptr);
  }
  ok = hostedActivateUpdate();
  avclLog("C6: записано %u байт, %s; перезагружаюсь", (unsigned)s_size, ok ? "включено" : "включение не подтвердилось");
  event("done", ok, ok ? "C6 обновлён, P4 перезагружается" : "записано, но C6 не подтвердил переключение", 100);
  drop(nullptr);
  delay(800);
  ESP.restart();
}

bool c6otaLine(const String &line) {
  if (!line.startsWith("c6ota ")) return false;
  String rest = line.substring(6);
  int sp = rest.indexOf(' ');
  String op = sp < 0 ? rest : rest.substring(0, sp), args = sp < 0 ? "" : rest.substring(sp + 1);
  if (s_writing) {
    if (op == "begin") event("refused", false, "запись в C6 уже идёт");
    return true;
  }
  if (op == "begin") {
    drop(nullptr);
    int s2 = args.indexOf(' ');
    long size = args.substring(0, s2).toInt();
    String hex = s2 < 0 ? "" : args.substring(s2 + 1);
    if (size < MIN_SIZE || size > MAX_SIZE) return drop("размер образа не подходит (64 КБ … 1.875 МБ)"), true;
    if (hex.length() != 64) return drop("формат: c6ota begin <размер> <sha256>"), true;
    for (int i = 0; i < 32; i++) s_want[i] = (uint8_t)strtol(hex.substring(2 * i, 2 * i + 2).c_str(), nullptr, 16);
    s_img = (uint8_t *)heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    if (!s_img) return drop("нет памяти под образ"), true;
    s_size = size;
    s_got = 0;
    s_lastPct = 0;
    s_active = true;
    avclLog("C6: принимаю образ %u байт", (unsigned)s_size);
    event("receive", true, "", 0);
  } else if (op == "data") {
    if (!s_active) return true;
    int s2 = args.indexOf(' ');
    uint32_t off = (uint32_t)args.substring(0, s2).toInt();
    if (s2 < 0 || off != s_got) return drop("кусок не по порядку"), true;
    int n = b64decode(args.c_str() + s2 + 1, s_img + s_got, s_size - s_got);
    if (n <= 0) return drop("плохой кусок"), true;
    s_got += n;
    uint32_t pct = (uint64_t)s_got * 100 / s_size;
    if (pct >= s_lastPct + 10) {
      s_lastPct = pct;
      event("receive", true, "", pct);
    }
  } else if (op == "end") {
    if (!s_active) return event("refused", false, "образ не принимался"), true;
    if (s_got != s_size) return drop("образ пришёл не целиком"), true;
    SHA256Builder sha;
    sha.begin();
    sha.add(s_img, s_size);
    sha.calculate();
    uint8_t got[32];
    sha.getBytes(got);
    if (memcmp(got, s_want, 32)) return drop("SHA-256 не совпал"), true;
    String version;
    const char *why = checkImage(args == "force", version);
    if (why) return drop(why), true;
    event("check", true, "образ проверен: " + version + ", пишу в C6");
    s_active = false;
    s_writing = true;
    xTaskCreate(writerTask, "c6ota", 6144, nullptr, 3, nullptr);
  } else {
    event("refused", false, "команды: c6ota begin / data / end");
  }
  return true;
}

String c6VersionJson() {
  uint32_t ma = 0, mi = 0, pa = 0, hma = 0, hmi = 0, hpa = 0;
  hostedGetSlaveVersion(&ma, &mi, &pa);
  hostedGetHostVersion(&hma, &hmi, &hpa);
  return String("{\"c6\":\"") + ma + "." + mi + "." + pa + "\",\"host\":\"" + hma + "." + hmi + "." + hpa + "\",\"match\":" +
         ((ma == hma && mi == hmi && pa == hpa) ? "true" : "false") + "}";
}
