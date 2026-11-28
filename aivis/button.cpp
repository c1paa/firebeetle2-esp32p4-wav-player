#include "button.h"

#include "audio.h"
#include "avcl.h"

#define LONG_MS 600         // shorter = "read", longer = "repeat"
#define PENDING_MAX_MS 20000  // an older press would surprise the user: drop it

static const int PINS[] = {35, 4, 23};
static const int N = sizeof PINS / sizeof PINS[0];
static bool (*s_canDeliver)();
static String s_pending;
static uint32_t s_pendingAt;

static void sendEvent(const String &json) {
  if (s_canDeliver && s_canDeliver()) {
    avclSendJson(AVCL_EVENT, json);
    return;
  }
  s_pending = json;  // the latest press wins
  s_pendingAt = millis();
}

static void flushPending() {
  if (!s_pending.length()) return;
  if (millis() - s_pendingAt > PENDING_MAX_MS) {
    avclLog("кнопка: нажатие не отправлено — 20 с не было компьютера или камеры");
    s_pending = "";
    audioTone(400, 120);  // a low tone: the press was not taken (no voice without the host)
    audioTone(300, 200);
  } else if (s_canDeliver()) {
    avclSendJson(AVCL_EVENT, s_pending);
    s_pending = "";
  }
}

static void buttonTask(void *) {
  uint32_t downAt[N] = {0};
  int stable[N], last[N], same[N] = {0};
  for (int i = 0; i < N; i++) stable[i] = last[i] = 1;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10));
    flushPending();
    for (int i = 0; i < N; i++) {
      int v = digitalRead(PINS[i]);
      same[i] = v == last[i] ? same[i] + 1 : 0;
      last[i] = v;
      if (same[i] < 2 || v == stable[i]) continue;  // 20 ms the same before it counts
      stable[i] = v;
      if (v == LOW) {
        downAt[i] = millis();
        // a short beep at once: the answer takes seconds (photo, recognition), the user must know the press was taken
        audioTone(1200, 60);
      } else {
        int ms = millis() - downAt[i];
        String ev = String("{\"event\":\"button\",\"press\":\"") + (ms >= LONG_MS ? "long" : "short") +
                    "\",\"pin\":" + PINS[i] + ",\"ms\":" + ms + "}";
        avclLog("кнопка GPIO%d: %s, %d мс", PINS[i], ms >= LONG_MS ? "долгое" : "короткое", ms);
        sendEvent(ev);
      }
    }
  }
}

void buttonBegin(bool (*canDeliver)()) {
  s_canDeliver = canDeliver;
  for (int i = 0; i < N; i++) pinMode(PINS[i], INPUT_PULLUP);
  xTaskCreatePinnedToCore(buttonTask, "button", 4096, nullptr, 4, nullptr, 0);
  avclLog("кнопки: BOOT (GPIO35), GPIO4, GPIO23 — коротко: прочитать, дольше 0,6 с: повторить");
}
