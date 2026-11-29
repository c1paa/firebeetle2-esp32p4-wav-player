#include "ota.h"

#include "avcl.h"
#include "camera.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <SHA2Builder.h>

#define TRIAL_MS 120000
#define PIECE_MAX 720

// Arduino marks a new firmware valid at once unless this says "later" (esp32-hal-misc.c, weak symbol):
// we keep it on trial until a host answers.
extern "C" bool verifyRollbackLater() { return true; }

static SemaphoreHandle_t s_lock;
static esp_ota_handle_t s_h;
static const esp_partition_t *s_part;
static bool s_active;
static uint32_t s_size, s_written, s_lastPct;
static uint8_t s_want[32];
static SHA256Builder s_sha;  // software SHA-256 of the Arduino core (~0.5 s for 1.6 MB)
static volatile bool s_trial, s_confirmed;

static void event(const char *stage, bool ok, const String &msg, int pct = -1) {
  String j = String("{\"event\":\"ota\",\"stage\":\"") + stage + "\",\"ok\":" + (ok ? "true" : "false") +
             ",\"off\":" + s_written;
  if (pct >= 0) j += String(",\"pct\":") + pct;
  if (msg.length()) j += ",\"msg\":\"" + jsonEscape(msg) + "\"";
  avclSendJson(AVCL_EVENT, j + "}");
}

static bool s_camStopped;  // the camera stream is stopped for the whole update (camera.h, FlashGuard)

static void stop(const char *why) {
  if (s_active) esp_ota_abort(s_h);
  s_active = false;
  if (s_camStopped) {
    s_camStopped = false;
    camFlashEnd();
  }
  if (why) {
    avclLog("обновление: отказ — %s", why);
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

static bool hex32(const String &s, uint8_t *out) {
  if (s.length() != 64) return false;
  for (int i = 0; i < 32; i++) {
    char b[3] = {s[2 * i], s[2 * i + 1], 0};
    char *e;
    long v = strtol(b, &e, 16);
    if (*e) return false;
    out[i] = (uint8_t)v;
  }
  return true;
}

static void doBegin(const String &args) {
  if (s_active) stop(nullptr);
  int sp = args.indexOf(' ');
  long size = args.substring(0, sp).toInt();
  s_part = esp_ota_get_next_update_partition(nullptr);
  s_written = 0;
  if (!s_part) return stop("нет второго раздела программы (нужна таблица partitions_aivis.csv, прошить по USB)");
  if (sp < 0 || !hex32(args.substring(sp + 1), s_want)) return stop("формат: ota begin <размер> <sha256>");
  if (size < 0x10000 || (uint32_t)size > s_part->size) return stop("размер образа не подходит к разделу");
  if (!s_camStopped) {  // a camera frame during a flash erase resets the board (camera.cpp, 29.11)
    camFlashBegin();
    s_camStopped = true;
  }
  esp_err_t e = esp_ota_begin(s_part, OTA_WITH_SEQUENTIAL_WRITES, &s_h);  // erased piece by piece, not 3 MB at once
  if (e != ESP_OK) return stop(esp_err_to_name(e));
  s_sha.begin();
  s_size = size;
  s_lastPct = 0;
  s_active = true;
  avclLog("обновление: начато, %u байт в раздел %s", (unsigned)s_size, s_part->label);
  event("begin", true, String("раздел ") + s_part->label);
}

static void doData(const String &args) {
  if (!s_active) return;  // after a refusal the host still has pieces in flight: ignore them quietly
  int sp = args.indexOf(' ');
  uint32_t off = (uint32_t)args.substring(0, sp).toInt();
  if (sp < 0 || off != s_written) return stop("кусок не по порядку");
  uint8_t b[PIECE_MAX + 4];
  int n = b64decode(args.c_str() + sp + 1, b, sizeof b);
  if (n <= 0 || s_written + n > s_size) return stop("плохой кусок");
  esp_err_t e = esp_ota_write(s_h, b, n);
  if (e != ESP_OK) return stop(esp_err_to_name(e));
  s_sha.add(b, n);
  s_written += n;
  uint32_t pct = (uint64_t)s_written * 100 / s_size;
  // every piece is acknowledged (the host's window); the percentage only every 5 %
  String j = String("{\"event\":\"ota\",\"stage\":\"data\",\"ok\":true,\"off\":") + s_written;
  if (pct >= s_lastPct + 5) {
    s_lastPct = pct;
    j += String(",\"pct\":") + pct;
  }
  avclSendJson(AVCL_EVENT, j + "}");
}

static void doEnd() {
  if (!s_active) return event("refused", false, "обновление не начато");
  if (s_written != s_size) return stop("образ пришёл не целиком");
  uint8_t got[32];
  s_sha.calculate();
  s_sha.getBytes(got);
  if (memcmp(got, s_want, 32)) return stop("SHA-256 не совпал");
  esp_err_t e = esp_ota_end(s_h);  // checks the image itself (header, segments, its own checksum)
  s_active = false;
  if (e != ESP_OK) {
    avclLog("обновление: образ не прошёл проверку: %s", esp_err_to_name(e));
    return event("refused", false, String("образ не прошёл проверку: ") + esp_err_to_name(e));
  }
  esp_app_desc_t d;
  String ver = esp_ota_get_partition_description(s_part, &d) == ESP_OK ? String(d.version) : String("?");
  e = esp_ota_set_boot_partition(s_part);
  if (e != ESP_OK) return event("refused", false, esp_err_to_name(e));
  avclLog("обновление: записано и проверено (%u байт), перезагружаюсь в %s", (unsigned)s_size, s_part->label);
  event("done", true, String("записано и проверено, перезагрузка; новая прошивка на пробе до ответа компьютера"), 100);
  delay(500);  // the event and the log leave first
  ESP.restart();
}

bool otaLine(const String &line) {
  if (!(line == "ota" || line.startsWith("ota "))) return false;
  xSemaphoreTake(s_lock, portMAX_DELAY);
  String rest = line.length() > 4 ? line.substring(4) : String("");
  int sp = rest.indexOf(' ');
  String op = sp < 0 ? rest : rest.substring(0, sp), args = sp < 0 ? "" : rest.substring(sp + 1);
  if (op == "data") doData(args);
  else if (op == "begin") doBegin(args);
  else if (op == "end") doEnd();
  else if (op == "abort") stop("отменено компьютером");
  else avclReply("ota", true, otaStateJson(), "");
  xSemaphoreGive(s_lock);
  return true;
}

bool otaAvailable() { return esp_ota_get_next_update_partition(nullptr) != nullptr; }

String otaStateJson() {
  const esp_partition_t *run = esp_ota_get_running_partition();
  const esp_app_desc_t *d = esp_app_get_description();
  String j = String("{\"running\":\"") + (run ? run->label : "?") + "\",\"version\":\"" + jsonEscape(d->version) +
             "\",\"trial\":" + (s_trial && !s_confirmed ? "true" : "false") +
             ",\"second_slot\":" + (otaAvailable() ? "true" : "false");
  if (s_active) j += String(",\"writing\":") + s_written + ",\"of\":" + s_size;
  return j + "}";
}

void otaHostSeen() {
  if (!s_trial || s_confirmed) return;
  s_confirmed = true;
  FlashGuard g;  // the confirmation is a flash write too
  esp_ota_mark_app_valid_cancel_rollback();
  avclLog("обновление: компьютер ответил — новая прошивка оставлена");
}

static void trialTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(TRIAL_MS));
  if (!s_confirmed) {
    avclLog("обновление: за %d с ни один компьютер не ответил — возвращаю прошлую прошивку", TRIAL_MS / 1000);
    delay(300);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
  vTaskDelete(nullptr);
}

void otaBegin() {
  s_lock = xSemaphoreCreateMutex();
  const esp_partition_t *run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  if (run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
    s_trial = true;
    avclLog("обновление: прошивка на пробе (%s): жду компьютер до %d с, иначе откат", run->label, TRIAL_MS / 1000);
    xTaskCreate(trialTask, "ota_trial", 3072, nullptr, 2, nullptr);
  } else if (run) {
    // a normal start (or the first one after a USB flash): nothing to confirm; keep the state clean
    esp_ota_mark_app_valid_cancel_rollback();
  }
}
