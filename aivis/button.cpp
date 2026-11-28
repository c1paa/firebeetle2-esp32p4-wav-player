#include "button.h"

#include "audio.h"
#include "avcl.h"
#include "net.h"

#define LONG_MS 600         // shorter = "read", longer = "repeat"
#define PENDING_MAX_MS 8000  // no host this long after a press: say "Нет связи" (an older press would surprise)

static const int PINS[] = {35, 4, 23};
static const int N = sizeof PINS / sizeof PINS[0];
static bool (*s_canDeliver)();
static String s_pending;
static uint32_t s_pendingAt;

// One press goes to ONE host channel (avclPrimary): over USB and Wi-Fi to the same computer it started two reads.
// Queued (avclPost): a frame going out holds the link for up to seconds, and a button task waiting for it turned a
// short press into a long one (failure review 29.11).
static bool deliver(const String &json) {
  uint8_t ch = avclPrimary();
  if (!ch || !(s_canDeliver && s_canDeliver())) return false;
  return avclPost(AVCL_EVENT, json, ch);
}

static void sendEvent(const String &json) {
  if (deliver(json)) return;
  s_pending = json;  // the latest press wins
  s_pendingAt = millis();
}

static void flushPending() {
  if (!s_pending.length()) return;
  if (millis() - s_pendingAt > PENDING_MAX_MS) {
    avclLog("кнопка: нажатие не отправлено — %d с нет компьютера (или камера ещё стартует)", PENDING_MAX_MS / 1000);
    s_pending = "";
    audioAlertNoLink();  // the user hears why nothing happens (docs/link.md), not silence
  } else if (deliver(s_pending)) {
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
        netActivity();  // the modem wakes now: the host's "snap" must not wait for the next beacon
        if (!avclPrimary()) netKick();  // during an outage: look for the host now, not after the back-off pause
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
  // BOOT (GPIO35) is handy on the desk, but held at power-on it starts the download mode: on the glasses use GPIO4/23
  avclLog("кнопки: BOOT (GPIO35), GPIO4, GPIO23 — коротко: прочитать, дольше 0,6 с: повторить");
}
