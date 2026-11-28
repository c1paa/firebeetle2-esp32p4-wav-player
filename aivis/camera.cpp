#include "camera.h"

#include <Preferences.h>
#include <fcntl.h>
#include <memory>
#include <string>
#include <sys/ioctl.h>
#include <vector>

#include "avcl.h"
#include "driver/i2c_master.h"
#include "driver/jpeg_encode.h"
#include "linux/videodev2.h"

// ESP_Video keeps the V4L2 file descriptor private and has no "query control range"; we need both for exposure
// and gain in real units, so its private members are opened up for this file only.
#define private public
#include <ESP_Video.h>
#undef private

static const int SCCB_SCL = 8, SCCB_SDA = 7;  // camera I2C (board pull-ups 2.2 kOhm)
static const uint8_t DW9807_ADDR = 0x0C;      // focus motor of Camera Module 3
static const int MAX_EXPOSURE_US = 10000;     // shorter = sharper in a hand / on the head; gain makes up the rest
static const float TARGET_P90 = 200.0f;       // white paper in the centre of the frame

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_vcm;
static ESPVideoClass s_video;
static ESPVideoCaptureDevClass s_cap;
static ESPVideoBufferClass s_buf;
static jpeg_encoder_handle_t s_jpeg;
static uint8_t *s_jpg;
static size_t s_jpgCap;
static bool s_ready;
static String s_err = "не запускалась";
static bool s_swap;  // RGB565 byte order of the frame (control "rgb_swap", for the JPEG and the statistics)
static int s_jpegQ = 92;
static int s_expUs = 10000, s_focus = 512, s_lastGood = -1;
static float s_gain = 1.0f;
static AfResult s_af = {-1, 0, 0, 0, "none"};
static Preferences s_prefs;

bool camReady() { return s_ready; }
const String &camError() { return s_err; }
uint32_t camWidth() { return s_buf.valid() ? s_buf.getWidth() : s_cap.getWidth(); }
uint32_t camHeight() { return s_buf.valid() ? s_buf.getHeight() : s_cap.getHeight(); }

// ---------------------------------------------------------------- V4L2 controls

static bool ctlSet(uint32_t cls, uint32_t id, int32_t v) {
  struct v4l2_ext_control c = {};
  c.id = id;
  c.value = v;
  struct v4l2_ext_controls cs = {};
  cs.ctrl_class = cls;
  cs.count = 1;
  cs.controls = &c;
  return s_cap.fd >= 0 && ioctl(s_cap.fd, VIDIOC_S_EXT_CTRLS, &cs) == 0;
}

static bool ctlQuery(uint32_t id, struct v4l2_query_ext_ctrl &q) {
  q = {};
  q.id = id;
  return s_cap.fd >= 0 && ioctl(s_cap.fd, VIDIOC_QUERY_EXT_CTRL, &q) == 0;
}

bool camSetExposureUs(int us) {
  struct v4l2_query_ext_ctrl q;
  int v = (us + 50) / 100;  // V4L2_CID_EXPOSURE_ABSOLUTE is in 100 us units
  if (ctlQuery(V4L2_CID_EXPOSURE_ABSOLUTE, q)) v = constrain(v, (int)q.minimum, (int)q.maximum);
  if (v < 1) v = 1;
  if (!ctlSet(V4L2_CID_CAMERA_CLASS, V4L2_CID_EXPOSURE_ABSOLUTE, v)) return false;
  s_expUs = v * 100;
  return true;
}

bool camSetGain(float g) {
  struct v4l2_query_ext_ctrl q;
  if (!ctlQuery(V4L2_CID_GAIN, q)) return false;
  if (q.type == V4L2_CTRL_TYPE_INTEGER) {  // the IMX708 driver: gain x (minimum), e.g. 100 = x1.0
    int64_t v = llroundf(g * (float)q.minimum);
    v = constrain(v, q.minimum, q.maximum);
    if (!ctlSet(V4L2_CID_USER_CLASS, V4L2_CID_GAIN, (int32_t)v)) return false;
    s_gain = (float)v / (float)q.minimum;
    return true;
  }
  // a menu of gain values: the one closest to g x (first entry)
  struct v4l2_querymenu m = {};
  m.id = V4L2_CID_GAIN;
  m.index = q.minimum;
  if (ioctl(s_cap.fd, VIDIOC_QUERYMENU, &m) != 0 || m.value <= 0) return false;
  int64_t base = m.value, target = llroundf(g * (float)base), bestD = INT64_MAX, bestV = base;
  uint32_t best = q.minimum;
  for (uint32_t i = q.minimum; i <= q.maximum; i++) {
    m.index = i;
    if (ioctl(s_cap.fd, VIDIOC_QUERYMENU, &m) == 0 && llabs(m.value - target) < bestD) {
      bestD = llabs(m.value - target);
      best = i;
      bestV = m.value;
    }
  }
  if (!ctlSet(V4L2_CID_USER_CLASS, V4L2_CID_GAIN, (int32_t)best)) return false;
  s_gain = (float)bestV / (float)base;
  return true;
}

int camExposureUs() { return s_expUs; }
float camGain() { return s_gain; }
int camFocus() { return s_focus; }

// ---------------------------------------------------------------- focus motor DW9807 (direct I2C)

static bool vcmWrite(uint8_t reg, uint8_t val) {
  uint8_t b[2] = {reg, val};
  return s_vcm && i2c_master_transmit(s_vcm, b, 2, 50) == ESP_OK;
}

bool camSetFocus(int pos) {
  pos = constrain(pos, 0, 1023);
  // DW9807: 0x02 control (0 = active), 0x03 position bits 9:8, 0x04 bits 7:0
  if (!vcmWrite(0x03, (pos >> 8) & 0x03) || !vcmWrite(0x04, pos & 0xFF)) return false;
  s_focus = pos;
  return true;
}

// ---------------------------------------------------------------- frames, statistics, JPEG

bool camGrab(uint32_t timeoutMs) {
  if (!s_ready) return false;
  (void)timeoutMs;  // captureBuffer() blocks until the next frame (~36 ms at 28 fps)
  s_buf = ESPVideoBufferClass();  // the previous frame goes back to the driver first
  s_buf = s_cap.captureBuffer();
  return s_buf.valid();
}

void camDrop(int frames) {
  for (int i = 0; i < frames; i++) camGrab();
}

static inline uint8_t green(const uint8_t *px) {
  uint16_t v = s_swap ? (uint16_t)(px[0] << 8 | px[1]) : (uint16_t)(px[1] << 8 | px[0]);
  return (uint8_t)(((v >> 5) & 0x3F) * 255 / 63);
}

// centre zone: the middle 40 % x 40 % of the frame
static void zone(uint32_t &x0, uint32_t &x1, uint32_t &y0, uint32_t &y1) {
  uint32_t w = camWidth(), h = camHeight();
  x0 = w * 3 / 10;
  x1 = w * 7 / 10;
  y0 = h * 3 / 10;
  y1 = h * 7 / 10;
}

float camZoneP90() {
  if (!s_buf.valid()) return -1;
  uint32_t hist[256] = {0}, n = 0, x0, x1, y0, y1, w = camWidth();
  zone(x0, x1, y0, y1);
  const uint8_t *p = s_buf.data();
  for (uint32_t y = y0; y < y1; y += 8)
    for (uint32_t x = x0; x < x1; x += 8) {
      hist[green(p + 2 * (y * w + x))]++;
      n++;
    }
  uint32_t acc = 0;
  for (int i = 0; i < 256; i++) {
    acc += hist[i];
    if (acc >= n * 9 / 10) return (float)i;
  }
  return 255;
}

float camSharpness() {
  if (!s_buf.valid()) return -1;
  uint32_t x0, x1, y0, y1, w = camWidth();
  zone(x0, x1, y0, y1);
  const uint8_t *p = s_buf.data();
  uint64_t sum = 0, n = 0;
  for (uint32_t y = y0; y < y1; y += 4)
    for (uint32_t x = x0; x + 2 < x1; x += 2) {
      int d = (int)green(p + 2 * (y * w + x + 2)) - (int)green(p + 2 * (y * w + x));
      sum += (uint64_t)(d * d);
      n++;
    }
  return n ? (float)sum / (float)n : 0;
}

bool camJpeg(int quality, const uint8_t **data, size_t *size, uint32_t *ms) {
  if (!s_buf.valid() || !s_jpeg) return false;
  uint32_t t0 = millis();
  jpeg_encode_cfg_t cfg = {};
  cfg.width = camWidth();
  cfg.height = camHeight();
  cfg.src_type = JPEG_ENCODE_IN_FORMAT_RGB565;
  cfg.sub_sample = JPEG_DOWN_SAMPLING_YUV420;
  cfg.image_quality = constrain(quality, 1, 100);
  cfg.pixel_reverse = s_swap;
  uint32_t out = 0;
  esp_err_t e = jpeg_encoder_process(s_jpeg, &cfg, s_buf.data(), cfg.width * cfg.height * 2, s_jpg, s_jpgCap, &out);
  if (e != ESP_OK) {
    avclLog("JPEG: ошибка %s", esp_err_to_name(e));
    return false;
  }
  *data = s_jpg;
  *size = out;
  if (ms) *ms = millis() - t0;
  return true;
}

// ---------------------------------------------------------------- exposure

bool camAutoExposureStep() {
  float p90 = camZoneP90();
  if (p90 < 0) return false;
  float ratio = TARGET_P90 / fmaxf(p90, 8.0f);
  if (p90 >= 250) ratio = 0.5f;  // clipped: the true value is unknown, halve
  if (fabsf(ratio - 1.0f) < 0.08f) return true;
  ratio = constrain(ratio, 0.25f, 4.0f);
  float budget = (float)s_expUs * s_gain * ratio;  // exposure x gain needed
  int exp = (int)fminf(budget, (float)MAX_EXPOSURE_US);
  float gain = fmaxf(1.0f, budget / (float)exp);
  camSetExposureUs(exp);
  camSetGain(gain);
  return false;
}

// ---------------------------------------------------------------- focus search

static float measureAt(int pos) {
  camSetFocus(pos);
  camDrop(2);  // the lens settles, frames already queued are old
  camGrab();
  return camSharpness();
}

static void scan(int from, int to, int step, int &bestPos, float &best, float &worst, int &points) {
  for (int p = constrain(from, 0, 1023); p <= constrain(to, 0, 1023); p += step) {
    float s = measureAt(p);
    points++;
    if (s > best) {
      best = s;
      bestPos = p;
    }
    if (worst < 0 || s < worst) worst = s;
  }
}

AfResult camFocusScan() {
  AfResult r = {s_focus, 0, 0, 0, "full"};
  if (!s_ready) return r;
  uint32_t t0 = millis();
  int bestPos = s_focus, points = 0;
  float best = -1, worst = -1;
  bool quick = false;
  if (s_lastGood >= 0) {  // most reads are at about the same distance as the last one
    scan(s_lastGood - 48, s_lastGood + 48, 24, bestPos, best, worst, points);
    quick = bestPos != constrain(s_lastGood - 48, 0, 1023) && bestPos != constrain(s_lastGood + 48, 0, 1023) &&
            best >= 1.2f * worst;
  }
  if (!quick) {  // 256: below the far end measured for a room
    best = -1;
    worst = -1;
    scan(256, 1023, 64, bestPos, best, worst, points);
  }
  int around = bestPos;
  scan(around - 16, around + 16, 8, bestPos, best, worst, points);
  camSetFocus(bestPos);
  camDrop(2);
  r = {bestPos, best, (int)(millis() - t0), points, quick ? "quick" : "full"};
  s_af = r;
  // a real peak becomes the start of the next search, kept across restarts (an empty frame must not)
  if (best >= 1.3f * worst && (s_lastGood < 0 || abs(bestPos - s_lastGood) >= 8)) {
    s_lastGood = bestPos;
    s_prefs.putInt("af_last", bestPos);
  }
  avclLog("фокус: линза %d, резкость %.1f, поиск %s, %d точек, %d мс", r.pos, r.sharp, r.kind, r.points, r.ms);
  return r;
}

AfResult camLastFocus() { return s_af; }

// ---------------------------------------------------------------- controls for the host

String camControlsJson() {
  return String("[") +
         "{\"name\":\"exposure_us\",\"group\":\"Экспозиция\",\"label\":\"Выдержка, мкс (по бумаге в центре, если ae=auto)\","
         "\"type\":\"int\",\"min\":100,\"max\":33000,\"step\":100,\"value\":" + s_expUs + "}," +
         "{\"name\":\"gain\",\"group\":\"Экспозиция\",\"label\":\"Усиление\",\"type\":\"float\",\"min\":1,\"max\":16,"
         "\"step\":0.1,\"value\":" + String(s_gain, 2) + "}," +
         "{\"name\":\"focus\",\"group\":\"Фокус\",\"label\":\"Линза DW9807 (0..1023)\",\"type\":\"int\",\"min\":0,"
         "\"max\":1023,\"step\":1,\"value\":" + s_focus + "}," +
         "{\"name\":\"jpeg_q\",\"group\":\"Вывод\",\"label\":\"Качество JPEG снимка\",\"type\":\"int\",\"min\":10,"
         "\"max\":100,\"step\":1,\"value\":" + s_jpegQ + "}," +
         "{\"name\":\"rgb_swap\",\"group\":\"Вывод\",\"label\":\"Поменять байты RGB565 (если цвета/яркость странные)\","
         "\"type\":\"bool\",\"value\":" + (s_swap ? "true" : "false") + "}]";
}

String camStateJson() {
  return String("{\"exposure_us\":") + s_expUs + ",\"gain\":" + String(s_gain, 2) + ",\"focus\":" + s_focus +
         ",\"jpeg_q\":" + s_jpegQ + ",\"rgb_swap\":" + (s_swap ? "true" : "false") + "}";
}

int camJpegQuality() { return s_jpegQ; }

bool camSetControl(const String &name, const String &value, String &msg) {
  bool ok = false;
  if (name == "exposure_us") ok = camSetExposureUs(value.toInt());
  else if (name == "gain") ok = camSetGain(value.toFloat());
  else if (name == "focus") ok = camSetFocus(value.toInt());
  else if (name == "jpeg_q") { s_jpegQ = constrain(value.toInt(), 10, 100); ok = true; }
  else if (name == "rgb_swap") { s_swap = value == "1" || value == "true" || value == "on"; ok = true; }
  else { msg = "нет такого параметра " + name; return false; }
  msg = ok ? name + " = " + value : "не получилось: " + name;
  return ok;
}

String camSensorJson() {
  if (!s_ready) return String("{\"name\":\"ошибка\",\"error\":\"") + jsonEscape(s_err) + "\"}";
  return String("{\"name\":\"IMX708\",\"pid\":\"0x0708\",\"iface\":\"MIPI-CSI 2 lane\",\"capture\":[") + camWidth() + "," +
         camHeight() + "],\"lens\":\"Camera Module 3\",\"hfov_deg\":56.8,\"focus_motor\":" + (s_vcm ? "true" : "false") +
         "}";
}

// ---------------------------------------------------------------- start

bool camBegin() {
  s_prefs.begin("aivis", false);
  s_lastGood = s_prefs.getInt("af_last", -1);
  i2c_master_bus_config_t bc = {};
  bc.i2c_port = I2C_NUM_0;
  bc.sda_io_num = (gpio_num_t)SCCB_SDA;
  bc.scl_io_num = (gpio_num_t)SCCB_SCL;
  bc.clk_source = I2C_CLK_SRC_DEFAULT;
  bc.glitch_ignore_cnt = 7;
  bc.flags.enable_internal_pullup = true;
  if (i2c_new_master_bus(&bc, &s_bus) != ESP_OK) {
    s_err = "шина I2C камеры не создалась";
    return false;
  }
  ESPVideoCamConfigClass cam;
  if (!cam.begin(s_bus)) {
    s_err = "SCCB камеры не настроился";
    return false;
  }
  ESPVideoCSIConfigClass csi;
  csi.begin(cam);
  if (!s_video.begin(csi)) {
    s_err = "камера не найдена по CSI: проверь шлейф в разъёме J1 «CSI» и его сторону";
    return false;
  }
  if (!s_cap.begin(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, 3) || !s_cap.setFormat(ESP_VIDEO_FORMAT_RGB565) ||
      !s_cap.startCapture()) {
    s_err = "поток кадров не запустился";
    return false;
  }
  // the lens motor on the same bus; without it the lens stays at rest (focused far)
  i2c_device_config_t dc = {};
  dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dc.device_address = DW9807_ADDR;
  dc.scl_speed_hz = 100000;
  if (i2c_master_probe(s_bus, DW9807_ADDR, 50) == ESP_OK && i2c_master_bus_add_device(s_bus, &dc, &s_vcm) == ESP_OK) {
    vcmWrite(0x02, 0x00);  // active
    camSetFocus(s_lastGood >= 0 ? s_lastGood : 512);
  } else {
    s_vcm = nullptr;
    avclLog("мотор фокуса DW9807 (0x0C) не отвечает: фокус не меняется");
  }
  jpeg_encode_engine_cfg_t ec = {};
  ec.timeout_ms = 200;
  jpeg_encode_memory_alloc_cfg_t mc = {};
  mc.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER;
  if (jpeg_new_encoder_engine(&ec, &s_jpeg) != ESP_OK ||
      !(s_jpg = (uint8_t *)jpeg_alloc_encoder_mem(1536 * 1024, &mc, &s_jpgCap))) {
    s_err = "аппаратный JPEG не запустился";
    return false;
  }
  s_ready = true;
  s_err = "";
  camSetExposureUs(s_expUs);
  camSetGain(s_gain);
  camGrab();
  avclLog("камера: %ux%u RGB565, выдержка %d мкс, усиление %.2f, линза %d", (unsigned)camWidth(),
          (unsigned)camHeight(), s_expUs, s_gain, s_focus);
  return true;
}
