// Data path: host line "pcm <base64>" -> ring buffer in PSRAM (4 s) -> writer task -> speech processing
// (speech_dsp.c) -> I2S0 -> MAX98357A. The ESP-IDF I2S driver directly (ESP_I2S of the Arduino core wraps the same
// driver): this is the code that already played speech on this board.
//
// 29.11 (failure review + small-speaker research, aivis-capturesys docs/research-2026-11-29.md):
//  * own ring buffer under a mutex instead of a FreeRTOS stream buffer: four tasks write sound (USB and Wi-Fi
//    readers, the button task, the network task), which a stream buffer does not allow, and it can not be reset
//    while the writer waits on it - "pcm_stop" was applied late and ate the start of the next phrase;
//  * pcm_stop keeps the next 5 ms and fades them out: a wave cut mid-way clicks;
//  * the amplifier: SD high, then 10 ms of zeros before the first sound (it ramps up for ~7 ms and would swallow
//    the first consonant); off: SD low first, then the I2S clocks (the datasheet: never stop LRCLK while BCLK runs);
//  * volume in dB (-30..0 dB over 15..100 %), never below 15 %: 0 made the glasses mute with no way back by voice.
#include "audio.h"

#include <Preferences.h>
#include <math.h>

#include "avcl.h"
#include "camera.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "no_link_pcm.h"
#include "speech_dsp.h"

#define PIN_BCLK GPIO_NUM_48
#define PIN_WS GPIO_NUM_49
#define PIN_DOUT GPIO_NUM_50
#define PIN_SD GPIO_NUM_52
#define RING_SAMPLES (AUDIO_RATE * 4)  // 4 s; the host keeps at most 1.5 s ahead
#define CHUNK 256                      // samples per I2S write (16 ms)
#define IDLE_MS 300
#define FADE_SAMPLES 80                // 5 ms
#define LEAD_ZEROS 160                 // 10 ms after SD goes high
#define VOLUME_MIN 15

static i2s_chan_handle_t s_tx;
static int16_t *s_ring;
static volatile uint32_t s_rd, s_wr;    // sample counters (index = counter % RING_SAMPLES)
static SemaphoreHandle_t s_lock;        // senders and the drop
static SemaphoreHandle_t s_more;        // "data arrived" for the writer
static volatile bool s_fadeOut, s_playing;
static volatile int s_volume = 85;
static volatile bool s_dsp = true;
static sdsp_state s_sdsp;
static bool s_ready;

static void ampOn(bool on) { gpio_set_level(PIN_SD, on ? 1 : 0); }

static uint32_t avail() { return s_wr - s_rd; }

// copy up to n samples out of the ring (writer task only)
static int take(int16_t *dst, int n) {
  xSemaphoreTake(s_lock, portMAX_DELAY);
  uint32_t a = avail();
  if ((uint32_t)n > a) n = a;
  for (int i = 0; i < n; i++) dst[i] = s_ring[(s_rd + i) % RING_SAMPLES];
  s_rd += n;
  xSemaphoreGive(s_lock);
  return n;
}

static void writerTask(void *) {
  static int16_t buf[CHUNK];
  static const int16_t zeros[LEAD_ZEROS] = {0};
  bool running = false;
  for (;;) {
    int n = take(buf, CHUNK);
    if (n == 0) {
      // nothing queued: wait for more; after IDLE_MS of silence the amplifier and the clocks go off
      if (xSemaphoreTake(s_more, pdMS_TO_TICKS(running ? IDLE_MS : 1000)) == pdTRUE) continue;
      if (running) {
        ampOn(false);  // SD first ...
        vTaskDelay(pdMS_TO_TICKS(2));
        i2s_channel_disable(s_tx);  // ... then the clocks
        running = false;
        s_playing = false;
        sdsp_reset(&s_sdsp);  // the next sound is a new utterance
      }
      continue;
    }
    bool fade = s_fadeOut;
    if (fade) s_fadeOut = false;
    if (!running) {
      i2s_channel_enable(s_tx);
      ampOn(true);
      size_t done = 0;
      i2s_channel_write(s_tx, zeros, sizeof zeros, &done, portMAX_DELAY);  // the amplifier's own ramp-up
      running = true;
      s_playing = true;
    }
    sdsp_set_volume(&s_sdsp, s_volume);
    s_sdsp.enabled = s_dsp;
    sdsp_process(&s_sdsp, buf, n);
    if (fade) {
      for (int i = 0; i < n; i++) buf[i] = (int16_t)(buf[i] * (float)(n - i) / n);
      sdsp_reset(&s_sdsp);  // what follows is a new utterance
    }
    size_t done = 0;
    i2s_channel_write(s_tx, buf, n * 2, &done, portMAX_DELAY);
  }
}

bool audioBegin() {
  Preferences p;
  p.begin("aivis", true);
  if (p.isKey("vol_db")) {
    s_volume = p.getInt("vol_db", 85);
  } else if (p.isKey("volume")) {
    // up to 0.5.0 the volume multiplied the samples (60 % = -4.4 dB): keep the same loudness on the dB scale
    int old = constrain(p.getInt("volume", 60), 1, 100);
    s_volume = constrain((int)lroundf(100.0f * (1.0f + 20.0f * log10f(old / 100.0f) / 30.0f)), VOLUME_MIN, 100);
    avclLog("звук: старая громкость %d %% (множитель) = %d %% в дБ", old, (int)s_volume);
  }
  s_dsp = p.getBool("dsp", true);
  p.end();
  s_volume = constrain((int)s_volume, VOLUME_MIN, 100);
  sdsp_init(&s_sdsp, s_dsp);

  gpio_config_t sd = {};
  sd.pin_bit_mask = 1ULL << PIN_SD;
  sd.mode = GPIO_MODE_OUTPUT;
  gpio_config(&sd);
  ampOn(false);

  // I2S1, not I2S0: on the P4 only I2S0 can receive from a PDM microphone (soc_caps.h: PDM RX lines "On I2S0"),
  // and the board's own microphone is PDM (mic.cpp, 29.11: ESP_ERR_NOT_SUPPORTED on I2S1). Same pins either way.
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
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

  s_ring = (int16_t *)heap_caps_malloc(RING_SAMPLES * 2, MALLOC_CAP_SPIRAM);
  s_lock = xSemaphoreCreateMutex();
  s_more = xSemaphoreCreateBinary();
  if (!s_ring || !s_lock || !s_more) return avclLog("звук: нет памяти под очередь"), false;
  xTaskCreatePinnedToCore(writerTask, "audio", 4096, nullptr, 7, nullptr, 0);
  s_ready = true;
  avclLog("звук: MAX98357A, I2S1 BCLK 48, LRC 49, DIN 50, SD 52, %d Гц, громкость %d %%, обработка речи %s", AUDIO_RATE,
          (int)s_volume, s_dsp ? "вкл" : "выкл");
  return true;
}

bool audioReady() { return s_ready; }
bool audioBusy() { return s_ready && (s_playing || avail() > 0); }
int audioVolume() { return s_volume; }
bool audioDsp() { return s_dsp; }

void audioSetVolume(int percent) {
  s_volume = constrain(percent, VOLUME_MIN, 100);
  FlashGuard g;  // camera.h: no camera frame during a flash write
  Preferences p;
  p.begin("aivis", false);
  p.putInt("vol_db", s_volume);
  p.end();
}

void audioSetDsp(bool on) {
  s_dsp = on;
  FlashGuard g;  // camera.h: no camera frame during a flash write
  Preferences p;
  p.begin("aivis", false);
  p.putBool("dsp", on);
  p.end();
}

// append samples; waits (up to waitMs) while the ring is full
static bool put(const int16_t *pcm, uint32_t n, uint32_t waitMs) {
  uint32_t t0 = millis();
  while (n) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t room = RING_SAMPLES - avail(), k = n < room ? n : room;
    for (uint32_t i = 0; i < k; i++) s_ring[(s_wr + i) % RING_SAMPLES] = pcm[i];
    s_wr += k;
    xSemaphoreGive(s_lock);
    if (k) xSemaphoreGive(s_more);
    pcm += k;
    n -= k;
    if (n) {
      if (millis() - t0 > waitMs) return false;
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
  return true;
}

bool audioPlay(const void *pcm, size_t bytes, uint32_t waitMs) {
  if (!s_ready) return false;
  return put((const int16_t *)pcm, bytes / 2, waitMs);
}

void audioStop() {
  if (!s_ready) return;
  // at once and in order with what follows on the same channel: everything queued goes, except 5 ms that the
  // writer fades out (a wave cut mid-way clicks)
  xSemaphoreTake(s_lock, portMAX_DELAY);
  uint32_t a = avail();
  s_wr = s_rd + (a < FADE_SAMPLES ? a : FADE_SAMPLES);
  if (a) s_fadeOut = true;
  xSemaphoreGive(s_lock);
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
      blk[k] = hz ? (int16_t)(0.5f * 32767.0f * env * sinf(2.0f * (float)M_PI * hz * i / AUDIO_RATE)) : 0;
    }
    put(blk, k, 500);
  }
}

void audioTone(int hz, int ms) {
  if (s_ready) queueTone(hz, ms);
}

void audioAlertNoLink() {
  if (!s_ready) return;
  // the ESP-IDF firmware's signal: two short 660 Hz beeps, a pause, then the recorded phrase (docs/link.md)
  queueTone(660, 150);
  queueTone(0, 100);
  queueTone(660, 150);
  queueTone(0, 200);
  put((const int16_t *)NO_LINK_PCM, NO_LINK_PCM_LEN / 2, 1000);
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
    int16_t b[120];  // int16 storage: samples are read as int16 (no unaligned access on the P4)
    int n = b64decode(args, (uint8_t *)b, sizeof b);
    if (n < 0 || (n & 1)) err = "формат: pcm <base64 16-bit mono 16 kHz>";
    else if (!put(b, n / 2, 200)) err = "очередь звука полна";
  } else {
    int hz = 1000, ms = 300;
    sscanf(args, "%d %d", &hz, &ms);
    hz = constrain(hz, 100, 8000);
    ms = constrain(ms, 20, 3000);
    queueTone(hz, ms);
    msg = String("тон ") + hz + " Гц, " + ms + " мс, громкость " + (int)s_volume + " %";
  }
  return true;
}
