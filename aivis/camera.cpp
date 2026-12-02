#include "camera.h"

#include <Preferences.h>
#include <fcntl.h>
#include <memory>
#include <string>
#include <sys/ioctl.h>
#include <vector>

#include "esp_task_wdt.h"

#include "avcl.h"
#include "driver/i2c_master.h"
#include "driver/jpeg_encode.h"
#include "esp_heap_caps.h"
#include "esp_ldo_regulator.h"
#include "esp_memory_utils.h"
#include "linux/videodev2.h"

// ESP_Video keeps the V4L2 file descriptor private and has no "query control range"; we need both for exposure
// and gain in real units, so its private members are opened up for this file only.
#define private public
#include <ESP_Video.h>
#undef private

// The core's sensor search (esp_video_init) walks a list fixed when the core was built: 25 Espressif sensors, NOT
// the IMX708 add-on driver (mushbraindave/esp_cam_sensor_imx), although that driver is compiled in. Found 28.11:
// the search never tried address 0x1A and took 31 s (two Arducam drivers time out on the focus motor at 0x0C).
// So we detect the IMX708 ourselves and create the CSI video device with esp_video's own (internal) function,
// the same steps esp_video_init does after a successful detection (esp-video-components, esp_video_init.c).
extern "C" {
#include "esp_cam_sensor.h"
#include "esp_sccb_i2c.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_video_isp_ioctl.h"
#include "imx708.h"
#include "imx708_view.h"
typedef struct esp_video_csi_device_config {
  bool dont_init_ldo;
} esp_video_csi_device_config_t;  // private_include/esp_video_device_internal.h (esp_video 2.6.0)
esp_err_t esp_video_create_csi_video_device(esp_cam_sensor_device_t *cam_dev, const esp_video_csi_device_config_t *config);
}

static const int SCCB_SCL = 8, SCCB_SDA = 7;  // camera I2C (board pull-ups 2.2 kOhm)
static const uint8_t DW9807_ADDR = 0x0C;      // focus motor of Camera Module 3
static const int MAX_EXPOSURE_US = 10000;     // shorter = sharper in a hand / on the head; gain makes up the rest
static const float TARGET_P90 = 200.0f;       // white paper in the centre of the frame

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_vcm;
static ESPVideoCaptureDevClass s_cap;
static ESPVideoBufferClass s_buf;
static jpeg_encoder_handle_t s_jpeg;
static uint8_t *s_jpg;
static size_t s_jpgCap;
static bool s_ready;
static String s_err = "не запускалась";
static bool s_rot180;  // control "rotate180": camera mounted upside down (sensor V+H flip), kept in flash
static bool s_swap;
static bool s_turned;  // the current frame is already turned by 180 degrees  // RGB565 byte order of the frame (control "rgb_swap", for the JPEG and the statistics)
static int s_jpegQ = 92;
static int s_expUs = 10000, s_focus = 512, s_lastGood = -1;
static float s_gain = 1.0f;
static AfResult s_af = {-1, 0, 0, 0, "none"};
static Preferences s_prefs;
static esp_sccb_io_handle_t s_sccb;   // the sensor's registers (imx708_view.h)
static uint16_t s_moduleId;           // register 0x0000: bit 0x02 = Wide lens, 0x80 = no IR filter
static int s_view = IMX708_VIEW_FULL; // never saved: after a reset the camera always starts with the whole field
static const char *const VIEW_NAMES[IMX708_VIEWS] = {"full", "crop", "crop_fast"};
static void applyWb();  // white balance and black level (below); again after every stream restart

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

// The IMX708 driver takes exposure in sensor lines (V4L2_CID_EXPOSURE, 4..2624 step 2, 28.11); one line lasts
// frame period / frame length, measured at start (s_lineUs).
static float s_lineUs = 13.3f;
static float s_lineUsFull = 13.3f;  // the same in the view "full"

bool camSetExposureUs(int us) {
  struct v4l2_query_ext_ctrl q;
  int lines = (int)lroundf((float)us / s_lineUs);
  if (ctlQuery(V4L2_CID_EXPOSURE, q)) {
    lines = constrain(lines, (int)q.minimum, (int)q.maximum);
    if (q.step > 1) lines -= (lines - (int)q.minimum) % (int)q.step;
  }
  if (!ctlSet(V4L2_CID_USER_CLASS, V4L2_CID_EXPOSURE, lines)) return false;
  s_expUs = (int)lroundf(lines * s_lineUs);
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

// Upside-down camera: the frame is turned in memory (a 180-degree turn = the pixel array reversed), not with the
// sensor's flip bits: flipping the IMX708 changes its Bayer order and the ISP does not follow (28.11: green -> teal).
static void rotate180(uint8_t *data, uint32_t w, uint32_t h) {
  uint16_t *a = (uint16_t *)data, *b = a + (size_t)w * h - 1;
  while (a < b) {
    uint16_t t = *a;
    *a++ = *b;
    *b-- = t;
  }
}

static bool applyRotation() {  // the sensor itself stays unflipped
  ctlSet(V4L2_CID_USER_CLASS, V4L2_CID_VFLIP, 0);
  ctlSet(V4L2_CID_USER_CLASS, V4L2_CID_HFLIP, 0);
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

// ---------------------------------------------------------------- flash writes while the camera streams
// 29.11, found on the board: every write to flash (a setting, a firmware update) could reset the board with a
// hardware watchdog and no panic text. The camera's DMA interrupt (DW-GDMA) is IRAM-safe in this core and keeps
// running while flash is busy, but it calls the CSI driver's callbacks, which live in flash
// (CONFIG_CAM_CTLR_MIPI_CSI_ISR_CACHE_SAFE is off in the prebuilt libraries): a frame arriving during an erase is
// fatal. An erase (firmware update) always hit one; a short setting write sometimes did. Until the core is rebuilt
// with that option, the stream is stopped around every flash write.
// Only the main loop (which uses the frames) stops and starts the stream. Another task asking for a flash write
// (the network task saving the last host, a firmware update from a reading task) asks the main loop for a "flash
// window" and waits until the stream is stopped; the loop then waits (feeding its watchdog) until the window closes.
static TaskHandle_t s_loopTask;
static int s_loopDepth;                     // nested windows of the main loop itself
static volatile int s_remoteDepth;          // windows asked by other tasks
static SemaphoreHandle_t s_remoteLock, s_stopped, s_done;

static bool startStream() {
  // see camBegin: the start must allocate its DMA context in internal RAM, so the free PSRAM is held meanwhile
  std::vector<void *> held;
  for (size_t big; (big = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)) >= 64;) {
    void *b = heap_caps_malloc(big, MALLOC_CAP_SPIRAM);
    if (!b) break;
    held.push_back(b);
  }
  bool ok = s_cap.startCapture();
  for (void *b : held) heap_caps_free(b);
  if (ok) applyWb();
  if (!ok) {
    s_ready = false;
    s_err = "поток кадров не перезапустился после записи во флеш";
    avclLog("камера: %s", s_err.c_str());
  }
  return ok;
}

static void stopStream() {
  s_buf = ESPVideoBufferClass();  // the held frame goes back first
  s_cap.stopCapture();
}

// ---------------------------------------------------------------- views: the whole field / the middle 1:1

bool camWide() { return s_moduleId & 0x02; }
const char *camView() { return VIEW_NAMES[s_view]; }
static const char *afKey() { return camWide() ? "af_last_w" : "af_last"; }  // the two lenses focus at other positions

static bool writeView(int v) {
  for (size_t i = 0; i < IMX708_VIEW_REGS; i++)
    if (esp_sccb_transmit_reg_a16v8(s_sccb, imx708_view_regs[i].reg, imx708_view_regs[i].val[v]) != ESP_OK) {
      avclLog("камера: вид %s, регистр 0x%04x не записался", VIEW_NAMES[v], imx708_view_regs[i].reg);
      return false;
    }
  return imx708_set_frame_length(imx708_view_frame_lines[v]) == ESP_OK;
}

// Only from the main loop, like every stop and start of the stream. The exposure time and gain carry over; what a view
// needs differently (binning averages four pixels, the crop does not) the auto exposure finds in a step or two.
bool camSetView(const String &name, String &msg) {
  int v = -1;
  for (int i = 0; i < IMX708_VIEWS; i++)
    if (name == VIEW_NAMES[i]) v = i;
  if (v < 0) {
    msg = "нет такого вида: " + name + " (full, crop, crop_fast)";
    return false;
  }
  if (!s_ready || !s_sccb) {
    msg = "камера не готова";
    return false;
  }
  if (v == s_view) {
    msg = String("вид уже ") + name;
    return true;
  }
  uint32_t t0 = millis();
  int expUs = s_expUs;
  float gain = s_gain;
  stopStream();
  delay(s_view == IMX708_VIEW_CROP ? 80 : 45);  // the sensor finishes the frame it is reading before it stands by
  bool ok = writeView(v);
  if (!ok) writeView(v = s_view);  // back to what worked
  s_view = v;
  s_lineUs = s_lineUsFull * imx708_view_line_ratio[v];
  if (!startStream()) {
    msg = "поток кадров не запустился после смены вида";
    return false;
  }
  camSetExposureUs(expUs);
  camSetGain(gain);
  camDrop(2);  // the first frames still have the old exposure
  uint32_t ms = millis() - t0;
  static bool measured[IMX708_VIEWS];
  if (!measured[v]) {  // once per view: does the sensor really run at the rate the table promises?
    measured[v] = true;
    uint32_t t = micros();
    camDrop(4);
    avclLog("камера: вид %s, кадр %.1f мс (по расчёту %.1f), строка %.2f мкс", VIEW_NAMES[v],
            (micros() - t) / 4000.0f, imx708_view_frame_lines[v] * s_lineUs / 1000.0f, s_lineUs);
  }
  msg = String("вид ") + VIEW_NAMES[v] + ", " + ms + " мс";
  if (!ok) msg = String("вид ") + name + " не включился, остался " + VIEW_NAMES[v];
  return ok;
}

void camSetLoopTask() {
  s_loopTask = xTaskGetCurrentTaskHandle();
  s_remoteLock = xSemaphoreCreateRecursiveMutex();  // the same task may nest (an update that also saves a setting)
  s_stopped = xSemaphoreCreateBinary();
  s_done = xSemaphoreCreateBinary();
}

void camFlashBegin() {
  if (!s_ready || !s_loopTask) return;  // no stream yet: nothing can interrupt the write
  if (xTaskGetCurrentTaskHandle() == s_loopTask) {
    if (s_loopDepth++ == 0) stopStream();
    return;
  }
  xSemaphoreTakeRecursive(s_remoteLock, portMAX_DELAY);  // one remote window at a time
  if (s_remoteDepth++ > 0) return;  // already open (by this task)
  // the loop notices within one iteration; a snapshot in progress (focus search) may take ~3 s
  if (xSemaphoreTake(s_stopped, pdMS_TO_TICKS(8000)) != pdTRUE)
    avclLog("камера: главный цикл не остановил поток за 8 с — пишу во флеш с риском");
}

void camFlashEnd() {
  if (!s_loopTask) return;
  if (xTaskGetCurrentTaskHandle() == s_loopTask) {
    if (s_loopDepth > 0 && --s_loopDepth == 0 && s_ready) startStream();
    return;
  }
  if (!s_remoteDepth) return;  // the window was never opened (camera not ready then)
  if (--s_remoteDepth == 0) xSemaphoreGive(s_done);
  xSemaphoreGiveRecursive(s_remoteLock);
}

void camService() {
  if (!s_remoteDepth || !s_ready) return;
  stopStream();
  xSemaphoreGive(s_stopped);
  while (xSemaphoreTake(s_done, pdMS_TO_TICKS(1000)) != pdTRUE) esp_task_wdt_reset();  // a firmware update: ~1 min
  startStream();
}

bool camGrab(uint32_t timeoutMs) {
  if (!s_ready) return false;
  if (s_loopDepth) return false;  // stopped for a flash write
  (void)timeoutMs;  // captureBuffer() blocks until the next frame (~36 ms at 28 fps)
  s_buf = ESPVideoBufferClass();  // the previous frame goes back to the driver first
  s_buf = s_cap.captureBuffer();
  s_turned = false;  // turned only when it goes out (camJpeg): sharpness and brightness do not care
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
  if (s_rot180 && !s_turned) {  // 28.11: turning every frame made the focus search 8.6 s instead of 2.4 s
    rotate180(s_buf.data(), camWidth(), camHeight());
    s_turned = true;
  }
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

static bool s_aeMaxed;  // the last step could not brighten any more (longest exposure, highest gain)

bool camExposureMaxed() { return s_aeMaxed; }

static void awbStep();

bool camAutoExposureStep() {
  awbStep();
  float p90 = camZoneP90();
  if (p90 < 0) return false;
  s_aeMaxed = false;
  float ratio = TARGET_P90 / fmaxf(p90, 8.0f);
  if (p90 >= 250) ratio = 0.5f;  // clipped: the true value is unknown, halve
  if (fabsf(ratio - 1.0f) < 0.08f) return true;
  ratio = constrain(ratio, 0.25f, 4.0f);
  float budget = (float)s_expUs * s_gain * ratio;  // exposure x gain needed
  int exp = (int)fminf(budget, (float)MAX_EXPOSURE_US);
  float gain = fmaxf(1.0f, budget / (float)exp);
  int oldExp = s_expUs;
  float oldGain = s_gain;
  camSetExposureUs(exp);
  camSetGain(gain);
  // nothing changed: the sensor is at its limit (28.11: in the dark all 8 steps ran, ~0.9 s, for nothing)
  if (s_expUs == oldExp && fabsf(s_gain - oldGain) < 0.01f) {
    s_aeMaxed = ratio > 1.0f;
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- white balance and black level (29.11)
// Without them the picture was green (29.11, a snapshot: G/R 1.30, G/B 3.10 on the brightest tenth): the Arduino
// build runs no IPA for the IMX708. The core's libraries are built for chip revision >= 3.01 (sdkconfig
// CONFIG_ESP32P4_REV_MIN_FULL 301), so esp_video sends white balance to the v3 hardware gains (WBG), which our v1.3
// does not have, and has lens-shading tables (LSC, how our ESP-IDF firmware did WB) switched off: 0x106 "not
// supported" (tried in 0.9.4). What works on v1.3 through esp_video's stock controls:
//  * WB = gains on the diagonal of the colour matrix (CCM). A highlight that clipped green in RAW may turn a bit
//    pink; auto exposure keeps paper below clipping (p90 200 of 255);
//  * black level: the sensor's pedestal (IMX708: 64 of 1023 = 16 of 255) is multiplied by those gains, so each
//    channel gets its own gamma curve that starts at 16 x its gain (else shadows turn purple);
//  * auto WB by the bright, unclipped pixels of the centre zone (where the page is: paper is white), a damped step
//    with every exposure step.
static int s_ispFd = -1;
static bool s_awb = true, s_gammaExt = true;
static float s_wbR = 1.4f, s_wbB = 2.6f;  // start near this room's light (29.11); auto WB takes it from there
static int s_blc = 16;

static bool ispSet(uint32_t id, const void *p, size_t n) {
  if (s_ispFd < 0) return false;
  struct v4l2_ext_control c = {};
  c.id = id;
  c.size = n;
  c.p_u8 = (uint8_t *)p;
  struct v4l2_ext_controls cs = {};
  cs.ctrl_class = V4L2_CID_USER_CLASS;
  cs.count = 1;
  cs.controls = &c;
  return ioctl(s_ispFd, VIDIOC_S_EXT_CTRLS, &cs) == 0;
}

// a straight line from (black, 0) to (255, 255); x steps must be powers of two (esp_video_isp_gamma_t)
static void blackCurve(esp_video_isp_gamma_point_t *pt, float black) {
  static const uint8_t X[ISP_GAMMA_CURVE_POINTS_NUM] = {4, 8, 12, 16, 20, 24, 32, 40, 48, 64, 80, 96, 128, 160, 192, 255};
  black = constrain(black, 0.0f, 128.0f);
  for (int i = 0; i < ISP_GAMMA_CURVE_POINTS_NUM; i++) {
    float v = (X[i] - black) * 255.0f / (255.0f - black);
    pt[i].x = X[i];
    pt[i].y = (uint8_t)constrain(v + 0.5f, 0.0f, 255.0f);
  }
}

static void applyWb() {
  if (s_ispFd < 0) return;
  s_wbR = constrain(s_wbR, 0.5f, 3.9f);  // the CCM takes (-4, 4)
  s_wbB = constrain(s_wbB, 0.5f, 3.9f);
  esp_video_isp_ccm_t m = {};
  m.enable = true;
  m.matrix[0][0] = s_wbR;
  m.matrix[1][1] = 1.0f;
  m.matrix[2][2] = s_wbB;
  static bool told;
  if (!ispSet(V4L2_CID_USER_ESP_ISP_CCM, &m, sizeof m) && !told) {
    told = true;
    avclLog("камера: баланс белого (CCM) не принят ISP");
  }
  if (s_gammaExt) {
    esp_video_isp_gamma_ext_t g = {};
    g.enable = true;
    g.flags = ESP_VIDEO_ISP_GAMMA_EXT_FLAG_RED | ESP_VIDEO_ISP_GAMMA_EXT_FLAG_GREEN | ESP_VIDEO_ISP_GAMMA_EXT_FLAG_BLUE;
    blackCurve(g.red_points, s_blc * s_wbR);
    blackCurve(g.green_points, s_blc);
    blackCurve(g.blue_points, s_blc * s_wbB);
    if (ispSet(V4L2_CID_USER_ESP_ISP_GAMMA_EXT, &g, sizeof g)) return;
    s_gammaExt = false;
    avclLog("камера: гамма по каналам не принята — уровень чёрного общий");
  }
  esp_video_isp_gamma_t g = {};
  g.enable = true;
  blackCurve(g.points, s_blc);
  ispSet(V4L2_CID_USER_ESP_ISP_GAMMA, &g, sizeof g);
}

static inline void rgbAt(const uint8_t *px, int &r, int &g, int &b) {
  uint16_t v = s_swap ? (uint16_t)(px[0] << 8 | px[1]) : (uint16_t)(px[1] << 8 | px[0]);
  r = ((v >> 11) & 0x1F) * 255 / 31;
  g = ((v >> 5) & 0x3F) * 255 / 63;
  b = (v & 0x1F) * 255 / 31;
}

static void awbStep() {
  if (!s_awb || !s_buf.valid() || s_ispFd < 0) return;
  uint32_t x0, x1, y0, y1, w = camWidth();
  zone(x0, x1, y0, y1);
  const uint8_t *p = s_buf.data();
  uint32_t hist[256] = {0}, n = 0;
  for (uint32_t y = y0; y < y1; y += 8)
    for (uint32_t x = x0; x < x1; x += 8) {
      hist[green(p + 2 * (y * w + x))]++;
      n++;
    }
  int p50 = 0;
  for (uint32_t acc = 0; p50 < 255 && (acc += hist[p50]) < n / 2; p50++) {
  }
  uint64_t sr = 0, sg = 0, sb = 0, k = 0;
  for (uint32_t y = y0; y < y1; y += 8)
    for (uint32_t x = x0; x < x1; x += 8) {
      int r, g, b;
      rgbAt(p + 2 * (y * w + x), r, g, b);
      if (g < p50 || r > 247 || g > 247 || b > 247) continue;  // the brighter half (paper), nothing clipped
      sr += r, sg += g, sb += b, k++;
    }
  if (k < 50 || sg < k * 30 || !sr || !sb) return;  // too dark or too little to judge
  float kr = (float)sg / sr, kb = (float)sg / sb;
  if (fabsf(kr - 1) < 0.02f && fabsf(kb - 1) < 0.02f) return;
  s_wbR *= powf(kr, 0.7f);  // damped: the next frame shows the result
  s_wbB *= powf(kb, 0.7f);
  applyWb();
}

// ---------------------------------------------------------------- focus search

// Sharpness with the lens at `pos`. The frame being read out when the lens moves is partly old, so the second frame
// that *arrives* after the move is measured. Frames already waiting in the driver's queue (returned at once) do not
// count. 28.11: a fixed "drop 2, take 1" waited 3 frame times (~110 ms a point, 22 points = 2.4 s).
static float measureAt(int pos) {
  camSetFocus(pos);
  for (int fresh = 0, tries = 0; fresh < 2 && tries < 5; tries++) {
    uint32_t t = micros();
    camGrab();
    if (micros() - t > 4000) fresh++;  // waited for it: it was being read out after the move
  }
  return camSharpness();
}

struct Search {
  int bestPos = -1, points = 0;
  float best = -1, worst = -1;
  void add(int pos, float sh) {
    points++;
    if (sh > best) best = sh, bestPos = pos;
    if (worst < 0 || sh < worst) worst = sh;
  }
  float at(int pos) {
    float sh = measureAt(constrain(pos, 0, 1023));
    add(constrain(pos, 0, 1023), sh);
    return sh;
  }
};

// climb from `pos` in steps of `step` while the picture gets sharper; returns the sharpest position on the way
static int climb(Search &s, int pos, float here, int step) {
  for (;;) {
    int next = pos + step;
    if (next < 0 || next > 1023) return pos;
    float sh = s.at(next);
    if (sh <= here) return pos;
    pos = next;
    here = sh;
  }
}

// Contrast focus, fast path first:
//   1. the last good lens position and +-32 around it (3 points): most reads are at about the same distance;
//      if the middle is the sharpest, the peak is there; if a side is sharper, climb that way.
//   2. no peak (first start, a flat or empty scene): the whole travel 256..1023 in steps of 64, stopping once the
//      sharpness fell well below a clear peak (the page is usually 400..700: the far end is rarely needed).
//   3. +-12, then +-6 around the best (2 + 2 points).
AfResult camFocusScan() {
  AfResult r = {s_focus, 0, 0, 0, "full"};
  if (!s_ready) return r;
  uint32_t t0 = millis();
  Search s;
  bool quick = false;
  if (s_lastGood >= 0) {
    int c = constrain(s_lastGood, 32, 991);
    float mid = s.at(c), lo = s.at(c - 32), hi = s.at(c + 32);
    if (s.best >= 1.15f * s.worst) {  // the picture changes with the lens: there is something to focus on
      quick = true;
      if (lo > mid && lo >= hi) climb(s, c - 32, lo, -32);
      else if (hi > mid) climb(s, c + 32, hi, 32);
    }
  }
  if (!quick) {
    s = Search();
    int below = 0;  // points in a row well below a clear peak: two = past it, stop
    for (int pos = 256; pos <= 1023 && below < 2; pos += 64) {
      float sh = s.at(pos);
      below = (s.best >= 1.5f * s.worst && sh < 0.6f * s.best) ? below + 1 : 0;
    }
  }
  for (int d : {12, 6}) {
    int c = s.bestPos;
    s.at(c - d);
    s.at(c + d);
  }
  int bestPos = s.bestPos;
  float best = s.best, worst = s.worst;
  int points = s.points;
  camSetFocus(bestPos);
  camDrop(2);
  r = {bestPos, best, (int)(millis() - t0), points, quick ? "quick" : "full"};
  s_af = r;
  // a real peak becomes the start of the next search, kept across restarts (an empty frame must not)
  if (best >= 1.3f * worst && (s_lastGood < 0 || abs(bestPos - s_lastGood) >= 8)) {
    s_lastGood = bestPos;
    FlashGuard g;
    s_prefs.putInt(afKey(), bestPos);
  }
  avclLog("фокус: линза %d, резкость %.1f, поиск %s, %d точек, %d мс", r.pos, r.sharp, r.kind, r.points, r.ms);
  return r;
}

AfResult camLastFocus() { return s_af; }

void camSkipFocus(const char *why) {
  s_af = {s_focus, camSharpness(), 0, 0, why};
  avclLog("фокус: не ищу (%s), линза %d", why, s_focus);
}

// ---------------------------------------------------------------- controls for the host

String camControlsJson() {
  return String("[") +
         "{\"name\":\"view\",\"group\":\"Вид\",\"label\":\"full — весь кадр; crop — центр 1:1, мельче и ближе; "
         "crop_fast — то же вдвое чаще (опыт)\",\"type\":\"enum\",\"options\":[\"full\",\"crop\",\"crop_fast\"],"
         "\"value\":\"" + camView() + "\"}," +
         "{\"name\":\"exposure_us\",\"group\":\"Экспозиция\",\"label\":\"Выдержка, мкс (по бумаге в центре, если ae=auto)\","
         "\"type\":\"int\",\"min\":100,\"max\":33000,\"step\":100,\"value\":" + s_expUs + "}," +
         "{\"name\":\"gain\",\"group\":\"Экспозиция\",\"label\":\"Усиление\",\"type\":\"float\",\"min\":1,\"max\":16,"
         "\"step\":0.1,\"value\":" + String(s_gain, 2) + "}," +
         "{\"name\":\"focus\",\"group\":\"Фокус\",\"label\":\"Линза DW9807 (0..1023)\",\"type\":\"int\",\"min\":0,"
         "\"max\":1023,\"step\":1,\"value\":" + s_focus + "}," +
         "{\"name\":\"jpeg_q\",\"group\":\"Вывод\",\"label\":\"Качество JPEG снимка\",\"type\":\"int\",\"min\":10,"
         "\"max\":100,\"step\":1,\"value\":" + s_jpegQ + "}," +
         "{\"name\":\"awb\",\"group\":\"Цвет\",\"label\":\"Баланс белого сам (по белой бумаге в центре)\","
         "\"type\":\"bool\",\"value\":" + (s_awb ? "true" : "false") + "}," +
         "{\"name\":\"wb_r\",\"group\":\"Цвет\",\"label\":\"Усиление красного (вручную выключает автобаланс)\","
         "\"type\":\"float\",\"min\":0.5,\"max\":3.99,\"step\":0.01,\"value\":" + String(s_wbR, 2) + "}," +
         "{\"name\":\"wb_b\",\"group\":\"Цвет\",\"label\":\"Усиление синего (вручную выключает автобаланс)\","
         "\"type\":\"float\",\"min\":0.5,\"max\":3.99,\"step\":0.01,\"value\":" + String(s_wbB, 2) + "}," +
         "{\"name\":\"blc\",\"group\":\"Цвет\",\"label\":\"Уровень чёрного датчика, из 255 (IMX708: 16)\","
         "\"type\":\"int\",\"min\":0,\"max\":48,\"step\":1,\"value\":" + s_blc + "}," +
         "{\"name\":\"rotate180\",\"group\":\"Вывод\",\"label\":\"Камера стоит вверх ногами: перевернуть кадр\","
         "\"type\":\"bool\",\"value\":" + (s_rot180 ? "true" : "false") + "}," +
         "{\"name\":\"rgb_swap\",\"group\":\"Вывод\",\"label\":\"Поменять байты RGB565 (если цвета/яркость странные)\","
         "\"type\":\"bool\",\"value\":" + (s_swap ? "true" : "false") + "}]";
}

String camStateJson() {
  return String("{\"view\":\"") + camView() + "\",\"exposure_us\":" + s_expUs + ",\"gain\":" + String(s_gain, 2) + ",\"focus\":" + s_focus +
         ",\"jpeg_q\":" + s_jpegQ + ",\"rgb_swap\":" + (s_swap ? "true" : "false") + ",\"rotate180\":" + (s_rot180 ? "true" : "false") +
         ",\"awb\":" + (s_awb ? "true" : "false") + ",\"wb_r\":" + String(s_wbR, 2) + ",\"wb_b\":" + String(s_wbB, 2) +
         ",\"blc\":" + s_blc + "}";
}

int camJpegQuality() { return s_jpegQ; }

bool camSetControl(const String &name, const String &value, String &msg) {
  bool ok = false;
  if (name == "view") return camSetView(value, msg);
  if (name == "exposure_us") ok = camSetExposureUs(value.toInt());
  else if (name == "gain") ok = camSetGain(value.toFloat());
  else if (name == "focus") ok = camSetFocus(value.toInt());
  else if (name == "jpeg_q") { s_jpegQ = constrain(value.toInt(), 10, 100); ok = true; }
  else if (name == "rgb_swap") { s_swap = value == "1" || value == "true" || value == "on"; ok = true; }
  else if (name == "awb") { s_awb = value == "1" || value == "true" || value == "on"; ok = true; }
  else if (name == "wb_r" || name == "wb_b") {
    (name == "wb_r" ? s_wbR : s_wbB) = value.toFloat();
    s_awb = false;
    applyWb();
    ok = s_ispFd >= 0;
  }
  else if (name == "blc") { s_blc = constrain(value.toInt(), 0, 48); applyWb(); ok = s_ispFd >= 0; }
  else if (name == "rotate180") {
    s_rot180 = value == "1" || value == "true" || value == "on";
    ok = applyRotation();
    FlashGuard g;
    s_prefs.putBool("rot180", s_rot180);
  }
  else { msg = "нет такого параметра " + name; return false; }
  msg = ok ? name + " = " + value : "не получилось: " + name;
  return ok;
}

String camSensorJson() {
  if (!s_ready && s_err == "не запускалась") return "{\"name\":\"запускается…\"}";
  if (!s_ready) return String("{\"name\":\"ошибка\",\"error\":\"") + jsonEscape(s_err) + "\"}";
  return String("{\"name\":\"IMX708\",\"pid\":\"0x0708\",\"iface\":\"MIPI-CSI 2 lane\",\"capture\":[") + camWidth() + "," +
         camHeight() + "],\"module_id\":\"0x" + String(s_moduleId, HEX) + "\",\"lens\":\"Camera Module 3" +
         (camWide() ? " Wide" : "") + "\",\"view\":\"" + camView() + "\",\"hfov_deg\":" +
         String(imx708_view_hfov[camWide()][s_view != IMX708_VIEW_FULL], 1) + ",\"focus_motor\":" +
         (s_vcm ? "true" : "false") + "}";
}

// ---------------------------------------------------------------- start

bool camBegin() {
  s_prefs.begin("aivis", false);
  s_rot180 = s_prefs.getBool("rot180", false);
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
  // MIPI PHY supply: on-chip LDO channel 3 at 2.5 V, power-cycled as in the ESP-IDF firmware (camera_bringup.c):
  // after a reset without unplugging, the sensor kept its old state and did not answer
  static esp_ldo_channel_handle_t ldo;
  esp_ldo_channel_config_t lc = {};
  lc.chan_id = 3;
  lc.voltage_mv = 2500;
  if (esp_ldo_acquire_channel(&lc, &ldo) == ESP_OK) {
    esp_ldo_release_channel(ldo);
    delay(2000);
    if (esp_ldo_acquire_channel(&lc, &ldo) != ESP_OK) avclLog("камера: LDO3 не включился");
    delay(1000);
  } else {
    avclLog("камера: LDO3 занят или недоступен");
  }
  {  // who answers on the camera bus: 0x1A IMX708, 0x0C focus motor, 0x50 module EEPROM, 0x36 OV5647
    String who;
    for (uint8_t a : {0x1A, 0x0C, 0x50, 0x36, 0x10})
      if (i2c_master_probe(s_bus, a, 50) == ESP_OK) who += String(" 0x") + String(a, HEX);
    avclLog("камера: на шине отвечают:%s", who.length() ? who.c_str() : " никто");
  }
  uint32_t t0 = millis();
  {  // 1. the ISP video device only (no sensor search)
    esp_video_init_csi_config_t csi = {};
    csi.sccb_config.init_sccb = false;
    csi.sccb_config.i2c_handle = s_bus;
    csi.sccb_config.freq = 100000;
    csi.reset_pin = GPIO_NUM_NC;
    csi.pwdn_pin = GPIO_NUM_NC;
    csi.dont_init_ldo = true;  // LDO3 is ours (above)
    esp_video_init_config_t vc = {};
    vc.csi = &csi;
    esp_err_t e = esp_video_init_with_flags(&vc, ESP_VIDEO_INIT_FLAGS_ISP);
    if (e != ESP_OK) avclLog("камера: ISP не создался: %s", esp_err_to_name(e));
  }
  // 2. the IMX708 itself
  sccb_i2c_config_t sc = {};
  sc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  sc.device_address = IMX708_SCCB_ADDR;
  sc.scl_speed_hz = 100000;
  esp_sccb_io_handle_t io = nullptr;
  if (sccb_new_i2c_io(s_bus, &sc, &io) != ESP_OK) {
    s_err = "SCCB 0x1A не создался";
    return false;
  }
  esp_cam_sensor_config_t scfg = {};
  scfg.sccb_handle = io;
  scfg.reset_pin = GPIO_NUM_NC;
  scfg.pwdn_pin = GPIO_NUM_NC;
  scfg.sensor_port = ESP_CAM_SENSOR_MIPI_CSI;
  esp_cam_sensor_device_t *sensor = imx708_detect(&scfg);
  if (!sensor) {
    s_err = "IMX708 не ответил на 0x1A: проверь шлейф в J1 «CSI» и его сторону";
    return false;
  }
  s_sccb = io;
  {  // which module: the standard lens or the Wide one
    uint8_t hi = 0, lo = 0;
    if (esp_sccb_transmit_receive_reg_a16v8(io, 0x0000, &hi) == ESP_OK &&
        esp_sccb_transmit_receive_reg_a16v8(io, 0x0001, &lo) == ESP_OK)
      s_moduleId = (uint16_t)(hi << 8 | lo);
    avclLog("камера: модуль 0x%04x — Camera Module 3%s%s", s_moduleId, camWide() ? " Wide" : "",
            (s_moduleId & 0x80) ? " NoIR" : "");
    s_lastGood = s_prefs.getInt(afKey(), -1);
  }
  esp_err_t e = esp_cam_sensor_set_format(sensor, nullptr);  // the driver's default mode (1920x1080 RAW10)
  if (e != ESP_OK) avclLog("камера: формат по умолчанию не задался: %s", esp_err_to_name(e));
  // 3. the CSI video device on top of it (/dev/video0)
  esp_video_csi_device_config_t csiDev = {};
  csiDev.dont_init_ldo = true;
  e = esp_video_create_csi_video_device(sensor, &csiDev);
  avclLog("камера: IMX708 найден за %lu мс, устройство CSI: %s", (unsigned long)(millis() - t0), esp_err_to_name(e));
  if (e != ESP_OK) {
    s_err = String("устройство CSI не создалось: ") + esp_err_to_name(e);
    return false;
  }
  avclLog("камера: открываю поток");
  if (!s_cap.begin(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, 3)) {
    s_err = "устройство камеры не открылось";
    return false;
  }
  if (!s_cap.setFormat(ESP_VIDEO_FORMAT_RGB565)) {  // IMX708 RAW10 -> ISP -> RGB565 LE, 1920x1080 (28.11 VIDIOC_ENUM_FMT)
    s_err = "камера не дала формат RGB565";
    return false;
  }
  // The CSI controller keeps its state in a block from heap_caps_calloc(MALLOC_CAP_DEFAULT), and the DW-GDMA driver
  // refuses it unless it is in internal RAM. In this Arduino core MALLOC_CAP_DEFAULT goes to PSRAM first: even 256
  // bytes landed at 0x48... (28.11: "dw-gdma: user context not in internal RAM"; ESP-IDF 5.4.1 with our sdkconfig
  // did not do that). So for the moment of the start the free PSRAM is taken, and the start has to use internal RAM.
  // The frame buffers are already allocated (requestBuffer above). Freed right after.
  std::vector<void *> held;
  for (size_t big; (big = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)) >= 64;) {
    void *b = heap_caps_malloc(big, MALLOC_CAP_SPIRAM);
    if (!b) break;
    held.push_back(b);
  }
  {  // which controls the IMX708 driver offers (28.11: V4L2_CID_EXPOSURE_ABSOLUTE is not one of them)
    struct v4l2_query_ext_ctrl q = {};
    q.id = V4L2_CTRL_FLAG_NEXT_CTRL;
    for (int k = 0; k < 64 && ioctl(s_cap.fd, VIDIOC_QUERY_EXT_CTRL, &q) == 0; k++) {
      avclLog("ручка: 0x%08lx \"%s\" тип %lu, %lld..%lld шаг %llu, по умолч. %lld", (unsigned long)q.id, q.name,
              (unsigned long)q.type, (long long)q.minimum, (long long)q.maximum, (unsigned long long)q.step,
              (long long)q.default_value);
      q.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
    }
  }
  bool started = s_cap.startCapture();
  for (void *b : held) heap_caps_free(b);
  if (!started) {
    s_err = "поток кадров не запустился (start)";
    return false;
  }
  {  // line duration: frame period (measured) / frame length (driver)
    uint32_t fl = 0, flMin = 0, flMax = 0;
    uint32_t t = 0;
    for (int k = 0; k < 6; k++) {
      ESPVideoBufferClass b = s_cap.captureBuffer();
      if (k == 1) t = micros();
    }
    float periodUs = (micros() - t) / 5.0f;
    if (imx708_get_frame_length(&fl, &flMin, &flMax) == ESP_OK && fl > 0 && periodUs > 1000) {
      s_lineUs = s_lineUsFull = periodUs / (float)fl;
    }
    avclLog("камера: кадр %.1f мс (%.1f к/с), длина кадра %lu строк, строка %.2f мкс", periodUs / 1000, 1e6f / periodUs,
            (unsigned long)fl, s_lineUs);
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
  if (s_rot180) applyRotation();
  s_ispFd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
  if (s_ispFd < 0) avclLog("камера: ISP не открылся — без баланса белого");
  applyWb();
  camGrab();
  avclLog("камера: %ux%u RGB565, выдержка %d мкс, усиление %.2f, линза %d", (unsigned)camWidth(),
          (unsigned)camHeight(), s_expUs, s_gain, s_focus);
  return true;
}
