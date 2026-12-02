// AIVIS glasses firmware for FireBeetle 2 ESP32-P4 (Arduino / PlatformIO): the camera (stage 1) and the speaker
// (stage 3: the host synthesises speech, the board plays it).
// The board takes pictures (own exposure and focus, hardware JPEG) and talks to the host in the AVCL protocol of
// the AIVIS project, so the host side (Camera Lab: preview, reading, speech) works with it unchanged.
// Buttons: a press goes to the host as EVENT (short = read, long = repeat). Wi-Fi: the same packets over TCP (net.h).
//   build / flash:  pio run -e aivis -t upload        docs: docs/aivis.md
#include <Arduino.h>

#include "audio.h"
#include "avcl.h"
#include "button.h"
#include "c6ota.h"
#include "camera.h"
#include "mic.h"
#include "net.h"
#include "ota.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task_wdt.h"

#define FW_VERSION "aivis-arduino-p4 0.9.6"
static const char *FW = FW_VERSION;
// A mark the host looks for in an image before sending it over Wi-Fi (capturesys/device/p4ota.py): the player or
// another sketch has no update support, and flashing it by mistake would cut the glasses off until a USB flash.
extern "C" __attribute__((used)) const char AIVIS_IMAGE_MARK[] = "AIVIS-FIRMWARE:" FW_VERSION ";OTA:1";
// preview, per channel ([0] USB, [1] TCP): each host gets only the frames it asked for ("stream on", "credit N")
static bool s_stream[2];
static int s_credits[2];
static inline int chIdx(uint8_t ch) { return ch == AVCL_TCP ? 1 : 0; }
static bool s_aeAuto = true;   // exposure by the paper in the centre (else the host sets exposure_us / gain)
static uint32_t s_previewN = 0;
static volatile bool s_camDone = false;  // the camera task finished (successfully or not)

// why the board started: a watchdog reset left no panic text and no core dump on 29.11 - keep the reason visible
static const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power_on";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_USB: return "usb";
    case ESP_RST_JTAG: return "jtag";
    case ESP_RST_EXT: return "external";
    default: return "other";
  }
}

static String infoJson() {
  esp_chip_info_t chip;
  esp_chip_info(&chip);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BASE);
  char macs[18], rev[8];
  snprintf(macs, sizeof macs, "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  snprintf(rev, sizeof rev, "v%d.%d", chip.revision / 100, chip.revision % 100);
  String controls = camControlsJson();
  controls = String("[{\"name\":\"ae\",\"group\":\"Экспозиция\",\"label\":\"Экспозиция: auto — по бумаге в центре\","
                    "\"type\":\"enum\",\"options\":[\"auto\",\"manual\"],\"value\":\"") +
             (s_aeAuto ? "auto" : "manual") + "\"}," +
             "{\"name\":\"volume\",\"group\":\"Звук\",\"label\":\"Громкость динамика, % (MAX98357A на 3.3 В: не "
             "больше ~0.8 Вт); шкала в дБ: 5 % = 1.5 дБ\",\"type\":\"int\",\"min\":15,\"max\":100,\"step\":5,\"value\":" +
             audioVolume() + "}," +
             "{\"name\":\"dsp\",\"group\":\"Звук\",\"label\":\"Обработка речи для маленького динамика (срез низов, "
             "компрессор, ограничитель)\",\"type\":\"bool\",\"value\":" + (audioDsp() ? "true" : "false") + "}," +
             "{\"name\":\"power_save\",\"group\":\"Питание\",\"label\":\"Сон модема Wi-Fi через 30 с без дела (~-50 мА; "
             "просыпается по нажатию)\",\"type\":\"bool\",\"value\":" + (netPowerSave() ? "true" : "false") + "}," +
             controls.substring(1);
  // "audio" even without the camera: the host then speaks through the board (28.11 in the ESP-IDF firmware)
  // best_of: "snap N" sends only the sharpest of N frames (the host then waits for one)
  String feats = camReady() ? "\"snap\",\"burst\",\"best_of\",\"focus_scan\",\"view\"" : "";
  if (audioReady()) feats += String(feats.length() ? "," : "") + "\"audio\"";
  feats += String(feats.length() ? "," : "") + "\"button\",\"wifi\"";
  if (otaAvailable()) feats += ",\"ota\"";
  feats += ",\"c6ota\",\"mic\"";
  return String("{\"proto\":1,\"fw\":\"") + FW + "\",\"build\":\"" __DATE__ " " __TIME__ "\"," +
         "\"board\":{\"id\":\"firebeetle2-esp32p4\",\"name\":\"DFRobot FireBeetle 2 ESP32-P4\"}," +
         "\"chip\":{\"model\":\"ESP32-P4\",\"rev\":\"" + rev + "\",\"cores\":" + chip.cores +
         ",\"flash_mb\":" + (ESP.getFlashChipSize() >> 20) + ",\"psram_mb\":" + (ESP.getPsramSize() >> 20) +
         ",\"mac\":\"" + macs + "\",\"reset\":\"" + resetReason() + "\"}," + "\"link\":{\"type\":\"usb-serial-jtag+tcp\",\"note\":\"Arduino / PlatformIO\"},\"net\":" + netStateJson() + "," +
         "\"sensor\":" + camSensorJson() + ",\"controls\":" + controls + ",\"presets\":[],\"features\":[" + feats + "]}";
}

static String stateJson() {
  String s = camStateJson();
  return String("{\"ae\":\"") + (s_aeAuto ? "auto" : "manual") + "\",\"volume\":" + audioVolume() + ",\"dsp\":" +
         (audioDsp() ? "true" : "false") + "," + s.substring(1);
}

static String frameMeta(const char *kind, int n, int q, uint32_t jpegMs) {
  AfResult af = camLastFocus();
  return String("{\"kind\":\"") + kind + "\",\"fmt\":\"jpeg\",\"view\":\"" + camView() + "\",\"w\":" + camWidth() + ",\"h\":" + camHeight() +
         ",\"n\":" + n + ",\"q\":" + q + ",\"exp_us\":" + camExposureUs() + ",\"gain\":" + String(camGain(), 2) +
         ",\"ae\":\"" + (s_aeAuto ? "zone" : "manual") + "\",\"focus\":" + camFocus() + ",\"af_sharp\":" +
         String(af.sharp, 1) + ",\"af_ms\":" + af.ms + ",\"zone_p90\":" + (int)camZoneP90() +
         ",\"tof_mm\":-1,\"gyro_dps\":-1,\"still\":\"off\",\"still_ms\":-1,\"jpeg_ms\":" + jpegMs + "}";
}

// exposure first (focus contrast needs a picture that is not black or white), then focus, then N stills
static void snap(int count, const String &id, uint8_t ch) {
  if (!s_camDone || !camReady()) {
    avclReply("snap", false, "камера не готова: " + camError(), id, ch);
    return;
  }
  count = constrain(count, 1, 5);
  uint32_t t0 = millis();
  int aeSteps = 0;
  if (s_aeAuto)
    for (; aeSteps < 8; aeSteps++) {
      if (!camGrab()) return avclReply("snap", false, "камера не дала кадр", id, ch);
      esp_task_wdt_reset();
      if (camAutoExposureStep()) break;
      camDrop(2);  // a new exposure shows two frames later
    }
  uint32_t tAe = millis();
  // Too dark even at the longest exposure and highest gain: there is nothing to focus on (contrast is noise) and
  // nothing to read; the host says "темно" 2 s sooner. Brightness in the centre: 90th percentile, 0..255.
  if (s_aeAuto && camExposureMaxed() && camZoneP90() < 60) camSkipFocus("темно");
  else camFocusScan();
  uint32_t tAf = millis();
  // The sharpest of `count` frames, chosen here, is the only one sent. 28.11 on school Wi-Fi: 3 frames (~970 KB)
  // took 0.7 s, and every third read one of them stalled for ~2 s more (lost packets wait for lwIP's retransmit
  // timer); the host then gave up on it. One frame: a third of the bytes and of the chances to hit a loss.
  // Sharpness: the same centre-zone contrast as the focus search (the host's choice was by sharpness too).
  int q = camJpegQuality();
  uint32_t sendMax = 0, bytes = 0, jpegMs = 0;
  extern uint32_t s_usbUs, s_tcpUs;
  s_usbUs = s_tcpUs = 0;
  static uint8_t *best = nullptr;
  static size_t bestCap = 0;
  size_t bestN = 0;
  float bestSharp = -1;
  String sharps;
  for (int i = 0; i < count; i++) {
    if (!camGrab()) return avclReply("snap", false, "камера не дала кадр", id, ch);
    esp_task_wdt_reset();
    float sh = camSharpness();
    sharps += String(i ? "," : "") + String(sh, 1);
    if (sh <= bestSharp) continue;
    const uint8_t *jpg;
    size_t n;
    uint32_t ms;
    if (!camJpeg(q, &jpg, &n, &ms)) {
      avclReply("snap", false, "JPEG не получился", id, ch);
      return;
    }
    if (n > bestCap) {
      free(best);
      bestCap = n + 64 * 1024;
      best = (uint8_t *)heap_caps_malloc(bestCap, MALLOC_CAP_SPIRAM);
      if (!best) {
        bestCap = 0;
        avclReply("snap", false, "нет памяти под снимок", id, ch);
        return;
      }
    }
    memcpy(best, jpg, n);
    bestN = n;
    bestSharp = sh;
    jpegMs = ms;
  }
  if (!bestN) return avclReply("snap", false, "ни одного кадра", id, ch);
  uint32_t ts = millis();
  String meta = frameMeta("snap", 1, q, jpegMs);
  meta = meta.substring(0, meta.length() - 1) + ",\"of\":" + count + ",\"sharp\":[" + sharps + "]}";
  avclSendFrame(AVCL_FRAME, meta, best, bestN, ch);  // to the host that asked
  sendMax = millis() - ts;
  bytes = bestN;
  uint32_t tEnd = millis();
  // where the time went (28.11: to find what makes the capture slow)
  avclReply("snap", true,
            String("лучший из ") + count + " (резкость " + sharps + "); экспозиция " + (tAe - t0) + " мс (" + aeSteps + " шаг.), фокус " + (tAf - tAe) +
                " мс, кадры " + (tEnd - tAf) + " мс (" + bytes / 1024 + " КБ, самый долгий " + sendMax + " мс; USB " + s_usbUs / 1000 + " мс, Wi-Fi " + s_tcpUs / 1000 + " мс)",
            id, ch);
}

static uint8_t previewMask() {
  uint8_t m = 0;
  if (s_stream[0] && s_credits[0] > 0 && avclHostAlive(AVCL_USB)) m |= AVCL_USB;
  if (s_stream[1] && s_credits[1] > 0 && avclHostAlive(AVCL_TCP)) m |= AVCL_TCP;
  return m;
}

static void preview() {
  if (!s_camDone) return;
  uint8_t mask = previewMask();
  if (!mask || !camReady() || !camGrab()) return;
  if (s_aeAuto && (s_previewN++ % 3) == 0) camAutoExposureStep();
  const uint8_t *jpg;
  size_t n;
  uint32_t ms;
  if (camJpeg(45, &jpg, &n, &ms)) {
    avclSendFrame(AVCL_FRAME, frameMeta("preview", 1, 45, ms), jpg, n, mask);
    if (mask & AVCL_TCP) netActivity();  // a preview over Wi-Fi: somebody is watching, frames must flow
    if (mask & AVCL_USB) s_credits[0]--;
    if (mask & AVCL_TCP) s_credits[1]--;
  }
}

static void command(String line, uint8_t ch) {
  String id;
  // USB noise when the host opens the port arrives glued to the first command ("\0\0\x10\0@\xE7hello"):
  // a command starts with a letter, '#' or '?'
  int k = 0;
  while (k < (int)line.length() && !isalnum((uint8_t)line[k]) && line[k] != '#' && line[k] != '?') k++;
  line = line.substring(k);
  line.trim();
  if (line.startsWith("#")) {
    int sp = line.indexOf(' ');
    id = line.substring(1, sp < 0 ? line.length() : sp);
    line = sp < 0 ? "" : line.substring(sp + 1);
  }
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp), args = sp < 0 ? "" : line.substring(sp + 1);
  args.trim();
  // real work wakes the Wi-Fi modem; the host's routine traffic (preview requests, pings) does not keep it awake
  if (cmd != "ping" && cmd != "state" && cmd != "credit" && cmd != "stream" && cmd != "hello" && cmd != "?")
    netActivity();
  if (cmd == "hello" || cmd == "?") {
    // a firmware on trial after an update is kept once the link it came over works: Wi-Fi (or USB when there is
    // no Wi-Fi at all) - a USB hello alone would keep a firmware whose Wi-Fi is broken (failure review 29.11)
    if (ch == AVCL_TCP || !netConfigured()) otaHostSeen();
    avclSendJson(AVCL_INFO, infoJson(), ch);
  } else if (cmd == "state") {
    avclSendJson(AVCL_STATE, stateJson(), ch);
  } else if (cmd == "stream") {
    int k = chIdx(ch);
    s_stream[k] = args != "off";
    if (!s_stream[k]) s_credits[k] = 0;
    avclReply(cmd, true, s_stream[k] ? "on" : "off", id, ch);
  } else if (cmd == "credit") {
    int k = chIdx(ch);
    s_credits[k] = constrain(s_credits[k] + args.toInt(), 0, 8);
  } else if (cmd == "snap") {
    snap(args.length() ? args.toInt() : 1, id, ch);
  } else if (cmd == "focus_scan") {
    if (!s_camDone || !camReady()) return avclReply(cmd, false, camError(), id, ch);
    camGrab();
    AfResult r = camFocusScan();
    avclReply(cmd, true, String("линза ") + r.pos + ", резкость " + String(r.sharp, 1) + ", поиск " + r.kind + ", " +
                             r.points + " точек, " + r.ms + " мс", id, ch);
  } else if (cmd == "set") {
    int s2 = args.indexOf(' ');
    String name = s2 < 0 ? args : args.substring(0, s2), value = s2 < 0 ? "" : args.substring(s2 + 1);
    value.trim();
    String msg;
    bool ok;
    if (name == "volume") {
      audioSetVolume(value.toInt());
      ok = true;
      msg = String("громкость ") + audioVolume() + " % (не ниже 15: иначе очки немые)";
    } else if (name == "power_save") {
      netSetPowerSave(value == "1" || value == "true" || value == "on");
      ok = true;
      msg = String("сон модема Wi-Fi между нажатиями ") + (netPowerSave() ? "вкл" : "выкл");
    } else if (name == "dsp") {
      audioSetDsp(value == "1" || value == "true" || value == "on");
      ok = true;
      msg = String("обработка речи ") + (audioDsp() ? "вкл" : "выкл");
    } else if (name == "ae") {
      s_aeAuto = value != "manual";
      ok = true;
      msg = String("ae = ") + (s_aeAuto ? "auto" : "manual");
    } else {
      if (name == "exposure_us" || name == "gain") s_aeAuto = false;  // a hand-set exposure is not overridden
      ok = camSetControl(name, value, msg);
    }
    avclReply(cmd, ok, msg, id, ch);
    if (name == "view") avclSendJson(AVCL_INFO, infoJson(), ch);  // the field of view (sensor.hfov_deg) changed
    avclSendJson(AVCL_STATE, stateJson(), ch);
  } else if (cmd == "tone") {
    String err, msg;
    audioCommand(cmd, args.c_str(), err, msg);
    avclReply(cmd, !err.length(), err.length() ? err : msg, id, ch);
  } else if (cmd == "ping") {
    // memory too: a slow leak over hours shows here before it reboots the board (failure review 29.11)
    String j = String("{\"cmd\":\"ping\",\"ok\":true,\"msg\":\"pong\",\"t_ms\":") + millis() +
               ",\"tier\":\"active\",\"cam\":\"" + (camReady() ? "ready" : "failed") + "\",\"wifi\":\"" + netState() +
               "\",\"ps\":\"" + (netDozing() ? "doze" : "awake") + "\",\"rssi\":" + netRssi() +
               ",\"heap_int\":" + heap_caps_get_free_size(MALLOC_CAP_INTERNAL) +
               ",\"heap_int_min\":" + heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) +
               ",\"psram_free\":" + heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    if (id.length()) j += ",\"id\":\"" + jsonEscape(id) + "\"";
    avclSendJson(AVCL_REPLY, j + "}", ch);
  } else if (cmd == "mic") {  // voice commands: the host asks for the microphone while it listens
    String msg;
    bool ok = micCommand(args, ch, msg);
    avclReply(cmd, ok, msg, id, ch);
  } else if (cmd == "c6") {  // versions: the C6's firmware and what this core expects
    avclReply(cmd, true, c6VersionJson(), id, ch);
  } else if (cmd == "wifi" || cmd == "phone") {
    String msg;
    bool ok;
    netCommand(cmd, args, msg, ok);
    avclReply(cmd, ok, msg, id, ch);
  } else if (cmd == "reboot") {
    avclReply(cmd, true, "перезагружаюсь", id, ch);
    delay(100);
    ESP.restart();
  } else {
    avclReply(cmd, false, "неизвестная команда: " + cmd, id, ch);
  }
}

// The camera starts in its own task: finding the sensor can take long (the core tries every driver it has, ~16 s
// on 28.11), and meanwhile the board must answer the host (else Camera Lab gives up: "unknown firmware").
static void cameraTask(void *) {
  if (!camBegin()) avclLog("камера не запустилась: %s", camError().c_str());
  s_camDone = true;
  avclSendJson(AVCL_INFO, infoJson());  // the host learns the camera's state and features
  // Wi-Fi after the camera: during the camera start all free PSRAM is held (camera.cpp), and the Wi-Fi driver
  // allocating at that moment would take internal RAM the camera needs
  netBegin([]() { avclSendJson(AVCL_INFO, infoJson()); });
  vTaskDelete(nullptr);
}

// Speech lines, straight from the USB reading task (not through the main loop, which is busy with preview frames).
// pcm_stop goes the same way: it must stay in order with the pcm lines of the next phrase.
static bool fastLine(const String &line, uint8_t ch) {
  if (otaLine(line)) return true;  // firmware update: in order, not behind the busy main loop
  if (c6otaLine(line)) return true;  // Wi-Fi co-processor update: the same
  if (line.startsWith("pcm ")) {
    netActivity();  // speech is arriving
    String err, msg;
    audioCommand("pcm", line.c_str() + 4, err, msg);
    static uint32_t lastErr, bad;
    if (err.length()) bad++;
    if (err.length() && millis() - lastErr > 1000) {  // at most one complaint a second, not 180
      lastErr = millis();
      avclLog("звук: %s (плохих строк %u; длина %u, начало \"%.24s\", конец \"%s\")", err.c_str(), bad,
              line.length(), line.c_str(), line.c_str() + (line.length() > 12 ? line.length() - 12 : 0));
    }
    return true;
  }
  if (line == "pcm_stop") {
    audioStop();
    // queued, not sent here: this runs in a reading task, and waiting for a frame to finish going out would stop
    // reading the link - the host's next 65 KB of speech then filled the TCP window (failure review 29.11)
    avclPost(AVCL_REPLY, "{\"cmd\":\"pcm_stop\",\"ok\":true,\"msg\":\"очередь звука сброшена\"}", ch);
    return true;
  }
  return false;
}

void setup() {
  avclBegin();
  (void)*(volatile const char *)AIVIS_IMAGE_MARK;  // keep the mark: the linker drops what nobody reads
  otaBegin();
  audioBegin();
  micBegin();
  avclSetFastHandler(fastLine);
  buttonBegin([]() -> bool { return s_camDone; });
  esp_log_level_set("*", ESP_LOG_INFO);  // see where the camera start stops (stage 1 diagnostics)
  delay(300);
  avclLog("%s, собрано %s %s; причина запуска: %s", FW, __DATE__, __TIME__, resetReason());
  avclSendJson(AVCL_INFO, infoJson());
  xTaskCreatePinnedToCore(cameraTask, "camera", 8192, nullptr, 5, nullptr, 1);
  // Watchdog on the main loop: if the camera driver never returns a frame, loop() would hang for good (the user
  // hears 20 s of nothing on every press). 30 s: a snapshot with a full focus search takes ~3 s.
  esp_task_wdt_config_t wdt = {.timeout_ms = 30000, .idle_core_mask = 1, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wdt);
  esp_task_wdt_add(nullptr);
  camSetLoopTask();
}

void loop() {
  esp_task_wdt_reset();
  camService();  // another task wants to write flash: stop the camera stream for it
  String line;
  uint8_t ch;
  while (avclReadLine(line, ch)) command(line, ch);
  preview();
  if (!previewMask()) delay(5);
}
