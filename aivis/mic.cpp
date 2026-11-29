#include "mic.h"

#include <Preferences.h>

#include "avcl.h"
#include "camera.h"
#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"

#define RATE 16000
#define FRAME 320  // 20 ms
#define PDM_CLK GPIO_NUM_12
#define PDM_DIN GPIO_NUM_9
#define I2S_SCK GPIO_NUM_28
#define I2S_WS GPIO_NUM_29
#define I2S_SD GPIO_NUM_30

static i2s_chan_handle_t s_rx;
static volatile bool s_on;
static volatile uint8_t s_ch = AVCL_ALL;  // the host that asked gets the sound
static String s_src = "pdm";
static volatile int s_gain = 4;  // pdm: x2^gain; i2s: 24-bit sample >> (16 - gain) (ICS-43434: -26 dBFS at 94 dB SPL)
static String s_err;
static TaskHandle_t s_task;

static bool openChannel() {
  if (s_rx) return true;
  // PDM receive exists only on I2S0 on the P4 (the speaker moved to I2S1 for it); the I2S microphone takes I2S2
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(s_src == "pdm" ? I2S_NUM_0 : I2S_NUM_2, I2S_ROLE_MASTER);
  if (i2s_new_channel(&cc, nullptr, &s_rx) != ESP_OK) return s_err = "контроллер I2S занят", false;
  esp_err_t e;
  if (s_src == "pdm") {
    i2s_pdm_rx_config_t pc = {};
    pc.clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(RATE);
    pc.slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
    pc.gpio_cfg.clk = PDM_CLK;
    pc.gpio_cfg.din = PDM_DIN;
    e = i2s_channel_init_pdm_rx_mode(s_rx, &pc);
  } else {
    i2s_std_config_t sc = {};
    sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(RATE);
    sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
    sc.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;  // SEL tied to GND = left slot
    sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    sc.gpio_cfg.bclk = I2S_SCK;
    sc.gpio_cfg.ws = I2S_WS;
    sc.gpio_cfg.dout = I2S_GPIO_UNUSED;
    sc.gpio_cfg.din = I2S_SD;
    e = i2s_channel_init_std_mode(s_rx, &sc);
  }
  if (e != ESP_OK) {
    s_err = String("микрофон ") + s_src + ": " + esp_err_to_name(e);
    i2s_del_channel(s_rx);
    s_rx = nullptr;
    return false;
  }
  return true;
}

static void closeChannel() {
  if (!s_rx) return;
  i2s_channel_disable(s_rx);
  i2s_del_channel(s_rx);
  s_rx = nullptr;
}

static void micTask(void *) {
  static int32_t raw[FRAME];
  static int16_t pcm[FRAME];
  uint32_t seq = 0;
  bool running = false;
  for (;;) {
    if (!s_on) {
      if (running) closeChannel(), running = false;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
      continue;
    }
    if (!running) {
      if (!openChannel() || i2s_channel_enable(s_rx) != ESP_OK) {
        avclLog("микрофон не запустился: %s", s_err.c_str());
        s_on = false;
        continue;
      }
      running = true;
      size_t g;
      for (int k = 0; k < 3; k++) i2s_channel_read(s_rx, raw, sizeof raw, &g, pdMS_TO_TICKS(100));  // start-up noise
    }
    size_t got = 0;
    bool pdm = s_src == "pdm";
    size_t want = pdm ? FRAME * 2 : FRAME * 4;
    if (i2s_channel_read(s_rx, raw, want, &got, pdMS_TO_TICKS(200)) != ESP_OK || !got) continue;
    size_t n;
    int g = s_gain;
    if (pdm) {  // the P4's PDM-to-PCM filter gives 16-bit samples
      n = got / 2;
      const int16_t *in = (const int16_t *)raw;
      for (size_t i = 0; i < n; i++) {
        int32_t v = (int32_t)in[i] << g;
        pcm[i] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
      }
    } else {  // 32-bit slot, 24 valid bits at the top
      n = got / 4;
      for (size_t i = 0; i < n; i++) {
        int32_t v = raw[i] >> (16 - g);
        pcm[i] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
      }
    }
    char meta[96];
    snprintf(meta, sizeof meta, "{\"kind\":\"mic\",\"rate\":%d,\"seq\":%lu,\"src\":\"%s\"}", RATE, (unsigned long)seq++,
             pdm ? "pdm" : "i2s");
    avclSendFrame(AVCL_AUDIO, meta, (const uint8_t *)pcm, n * 2, s_ch);
  }
}

bool micBegin() {
  Preferences p;
  p.begin("aivis", true);
  s_src = p.getString("mic_src", "pdm");
  s_gain = p.getInt("mic_gain", 4);
  p.end();
  return xTaskCreatePinnedToCore(micTask, "mic", 4096, nullptr, 4, &s_task, 0) == pdPASS;
}

bool micOn() { return s_on; }
String micSource() { return s_src; }

bool micCommand(const String &args, uint8_t ch, String &msg) {
  Preferences p;
  if (args == "on") {
    s_ch = ch;
    s_on = true;
    if (s_task) xTaskNotifyGive(s_task);
    msg = "микрофон вкл (" + s_src + ")";
  } else if (args == "off") {
    s_on = false;
    msg = "микрофон выкл";
  } else if (args == "pdm" || args == "i2s") {
    bool was = s_on;
    s_on = false;
    delay(300);  // the task closes the old channel
    s_src = args;
    FlashGuard g;  // camera.h: no camera frame during a flash write
    p.begin("aivis", false);
    p.putString("mic_src", s_src);
    p.end();
    s_on = was;
    if (s_task) xTaskNotifyGive(s_task);
    msg = "источник микрофона: " + s_src + (s_src == "pdm" ? " (встроенный, GPIO12/9)" : " (ICS-43434, GPIO28/29/30)");
  } else if (args.startsWith("gain ")) {
    s_gain = constrain(args.substring(5).toInt(), 0, 8);
    FlashGuard g;  // camera.h: no camera frame during a flash write
    p.begin("aivis", false);
    p.putInt("mic_gain", s_gain);
    p.end();
    msg = String("усиление микрофона ") + (int)s_gain;
  } else {
    msg = "mic on | off | pdm | i2s | gain 0..8";
    return false;
  }
  return true;
}
