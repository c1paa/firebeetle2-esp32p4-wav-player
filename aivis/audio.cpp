// Data path: host line "pcm <base64>" -> stream buffer in PSRAM (4 s) -> writer task -> I2S0 -> MAX98357A.
// The ESP-IDF I2S driver directly (ESP_I2S of the Arduino core wraps the same driver): this is the code that already
// played speech on this board. The amp is on (SD high) only while there is sound: an idle class-D amp hisses a little.
#include "audio.h"

#include <Preferences.h>
#include <math.h>

#include "avcl.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

#define PIN_BCLK GPIO_NUM_48
#define PIN_WS GPIO_NUM_49
#define PIN_DOUT GPIO_NUM_50
#define PIN_SD GPIO_NUM_52
#define QUEUE_BYTES (AUDIO_RATE * 2 * 4)  // 4 s; the host keeps at most 1.5 s ahead
#define CHUNK 512                         // bytes per I2S write (16 ms)
#define IDLE_MS 300

static i2s_chan_handle_t s_tx;
static StreamBufferHandle_t s_q;
static volatile int s_volume = 60;  // %: from 3.3 V the amp gives at most ~0.8 W anyway (Adafruit 3006 guide)
static volatile bool s_flush, s_playing;
static bool s_ready;

static void ampOn(bool on) { gpio_set_level(PIN_SD, on ? 1 : 0); }

static void writerTask(void *) {
  static int16_t buf[CHUNK / 2];
  bool running = false;
  for (;;) {
    size_t n = xStreamBufferReceive(s_q, buf, sizeof buf, pdMS_TO_TICKS(running ? IDLE_MS : 1000));
    if (s_flush) {
      s_flush = false;
      xStreamBufferReset(s_q);
      n = 0;
    }
    if (n < 2) {
      if (running) {  // silence: clocks and amp off
        i2s_channel_disable(s_tx);
        ampOn(false);
        running = s_playing = false;
      }
      continue;
    }
    if (!running) {
      i2s_channel_enable(s_tx);
      ampOn(true);
      running = s_playing = true;
    }
    int vol = s_volume;
    size_t ns = n / 2;
    for (size_t i = 0; i < ns; i++) buf[i] = (int16_t)((int32_t)buf[i] * vol / 100);
    size_t done = 0;
    i2s_channel_write(s_tx, buf, ns * 2, &done, portMAX_DELAY);
  }
}

bool audioBegin() {
  Preferences p;
  p.begin("aivis", true);
  s_volume = p.getInt("volume", 60);
  p.end();

  gpio_config_t sd = {};
  sd.pin_bit_mask = 1ULL << PIN_SD;
  sd.mode = GPIO_MODE_OUTPUT;
  gpio_config(&sd);
  ampOn(false);

  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cc.auto_clear_after_cb = true;  // an underrun plays zeros, not the last buffer again
  if (i2s_new_channel(&cc, &s_tx, nullptr) != ESP_OK) return avclLog("звук: I2S канал не создан"), false;
  i2s_std_config_t sc = {};
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_RATE);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  sc.gpio_cfg.bclk = PIN_BCLK;
  sc.gpio_cfg.ws = PIN_WS;
  sc.gpio_cfg.dout = PIN_DOUT;
  sc.gpio_cfg.din = I2S_GPIO_UNUSED;
  if (i2s_channel_init_std_mode(s_tx, &sc) != ESP_OK) return avclLog("звук: I2S не настроен"), false;

  s_q = xStreamBufferCreateWithCaps(QUEUE_BYTES, 2, MALLOC_CAP_SPIRAM);
  if (!s_q) return avclLog("звук: нет памяти под очередь"), false;
  xTaskCreatePinnedToCore(writerTask, "audio", 4096, nullptr, 7, nullptr, 0);
  s_ready = true;
  avclLog("звук: MAX98357A, I2S0 BCLK 48, LRC 49, DIN 50, SD 52, %d Гц, громкость %d %%", AUDIO_RATE, s_volume);
  return true;
}

bool audioReady() { return s_ready; }
bool audioBusy() { return s_ready && (s_playing || xStreamBufferBytesAvailable(s_q) > 0); }
int audioVolume() { return s_volume; }

void audioSetVolume(int percent) {
  s_volume = constrain(percent, 0, 100);
  Preferences p;
  p.begin("aivis", false);
  p.putInt("volume", s_volume);
  p.end();
}

bool audioPlay(const void *pcm, size_t bytes, uint32_t waitMs) {
  if (!s_ready) return false;
  const uint8_t *p = (const uint8_t *)pcm;
  while (bytes) {
    size_t n = bytes > CHUNK ? CHUNK : bytes;
    if (xStreamBufferSend(s_q, p, n, pdMS_TO_TICKS(waitMs)) != n) return false;
    p += n;
    bytes -= n;
  }
  return true;
}

void audioStop() { s_flush = true; }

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
    if (v < 0) {
      if (*in == ' ' || *in == '\r') continue;
      return -1;
    }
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

static void queueTone(int hz, int ms) {
  int total = AUDIO_RATE * ms / 1000, fade = AUDIO_RATE / 200;  // 5 ms ramps: no clicks
  int16_t blk[128];
  for (int i = 0; i < total;) {
    int k = 0;
    for (; k < 128 && i < total; k++, i++) {
      float env = 1.0f;
      if (i < fade) env = (float)i / fade;
      if (total - i < fade) env = (float)(total - i) / fade;
      blk[k] = (int16_t)(0.5f * 32767.0f * env * sinf(2.0f * (float)M_PI * hz * i / AUDIO_RATE));
    }
    xStreamBufferSend(s_q, blk, (size_t)k * 2, pdMS_TO_TICKS(500));
  }
}

void audioTone(int hz, int ms) {
  if (s_ready) queueTone(hz, ms);
}

bool audioCommand(const String &cmd, const char *args, String &err, String &msg) {
  if (cmd != "tone" && cmd != "pcm" && cmd != "pcm_stop") return false;
  if (!s_ready) {
    err = "звук не запущен (I2S)";
    return true;
  }
  if (cmd == "pcm_stop") {
    audioStop();
    msg = "очередь звука сброшена";
  } else if (cmd == "pcm") {
    uint8_t b[240];
    int n = b64decode(args, b, sizeof b);
    if (n < 0 || (n & 1)) err = "формат: pcm <base64 16-bit mono 16 kHz>";
    else if (xStreamBufferSend(s_q, b, n, pdMS_TO_TICKS(200)) != (size_t)n) err = "очередь звука полна";
  } else {
    int hz = 1000, ms = 300;
    sscanf(args, "%d %d", &hz, &ms);
    hz = constrain(hz, 100, 8000);
    ms = constrain(ms, 20, 3000);
    queueTone(hz, ms);
    msg = String("тон ") + hz + " Гц, " + ms + " мс, громкость " + s_volume + " %";
  }
  return true;
}
