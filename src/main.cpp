// FireBeetle 2 ESP32-P4 + MAX98357A: WAV-плеер с управлением из монитора порта
//
// Подключение (разъём P1 на плате):
//   MAX98357A BCLK -> GPIO48
//   MAX98357A LRC  -> GPIO49
//   MAX98357A DIN  -> GPIO50
//   MAX98357A GND  -> GND платы (+ минус отдельного блока питания)
//   MAX98357A VIN  -> +5V отдельного блока питания
//
// Файлы .wav кладутся в папку data/ и заливаются: pio run -t uploadfs
// Поддерживается: PCM, 8 или 16 бит, моно или стерео, любая частота.
//
// Команды в мониторе (pio device monitor), ввод + Enter:
//   1, 2, 3…  — играть трек с этим номером
//   s         — стоп
//   l         — список треков
//   + / -     — громче / тише
//   v 40      — громкость в процентах (0…100)

#include <Arduino.h>
#include <ESP_I2S.h>
#include <LittleFS.h>
#include <vector>
#include <algorithm>

constexpr int PIN_BCLK = 48;
constexpr int PIN_LRC  = 49;
constexpr int PIN_DIN  = 50;
constexpr int PIN_LED  = 3;

I2SClass i2s;
bool i2sStarted = false;
int volumePct = 50;

std::vector<String> tracks;

// ---------- Состояние плеера ----------
struct WavInfo {
  uint16_t channels;
  uint32_t sampleRate;
  uint16_t bitsPerSample;
  uint32_t dataSize;
};

File cur;
WavInfo curInfo{};
uint32_t bytesLeft = 0;
int curTrack = -1;

static uint32_t rd32(File &f) { uint32_t v = 0; f.read((uint8_t *)&v, 4); return v; }
static uint16_t rd16(File &f) { uint16_t v = 0; f.read((uint8_t *)&v, 2); return v; }

// Разбирает заголовок WAV; после успеха файл стоит на начале звуковых данных.
bool parseWav(File &f, WavInfo &w) {
  char id[4];
  if (f.read((uint8_t *)id, 4) != 4 || memcmp(id, "RIFF", 4) != 0) return false;
  rd32(f);
  if (f.read((uint8_t *)id, 4) != 4 || memcmp(id, "WAVE", 4) != 0) return false;

  bool haveFmt = false;
  while (f.available()) {
    if (f.read((uint8_t *)id, 4) != 4) return false;
    uint32_t size = rd32(f);
    if (memcmp(id, "fmt ", 4) == 0) {
      uint16_t format = rd16(f);
      w.channels = rd16(f);
      w.sampleRate = rd32(f);
      rd32(f);
      rd16(f);
      w.bitsPerSample = rd16(f);
      if (format != 1 && format != 0xFFFE) return false;
      f.seek(f.position() + size - 16);
      haveFmt = true;
    } else if (memcmp(id, "data", 4) == 0) {
      w.dataSize = size;
      return haveFmt;
    } else {
      f.seek(f.position() + size + (size & 1));
    }
  }
  return false;
}

void stopPlayback() {
  if (cur) cur.close();
  bytesLeft = 0;
  curTrack = -1;
  digitalWrite(PIN_LED, LOW);
  if (i2sStarted) { i2s.end(); i2sStarted = false; }  // тишина, без щелчков
}

void scanTracks() {
  tracks.clear();
  File root = LittleFS.open("/");
  for (File e = root.openNextFile(); e; e = root.openNextFile()) {
    String name = e.name();
    if (name.endsWith(".wav") || name.endsWith(".WAV")) tracks.push_back("/" + name);
  }
  std::sort(tracks.begin(), tracks.end());
}

void printTracks() {
  Serial.println("\nТреки:");
  for (size_t i = 0; i < tracks.size(); i++)
    Serial.printf("  %u. %s%s\n", i + 1, tracks[i].c_str() + 1,
                  (int)i == curTrack ? "   ◀ играет" : "");
  if (tracks.empty()) Serial.println("  (пусто — положи .wav в data/ и выполни pio run -t uploadfs)");
  Serial.printf("Громкость: %d%%. Команды: номер трека, s — стоп, l — список, +/- или v N — громкость\n",
                volumePct);
}

bool startTrack(int idx) {
  stopPlayback();
  if (idx < 0 || idx >= (int)tracks.size()) {
    Serial.printf("Нет трека с номером %d (всего %u)\n", idx + 1, tracks.size());
    return false;
  }
  cur = LittleFS.open(tracks[idx], "r");
  WavInfo w{};
  if (!cur || !parseWav(cur, w) || w.channels < 1 || w.channels > 2 ||
      (w.bitsPerSample != 8 && w.bitsPerSample != 16)) {
    Serial.printf("%s: не открывается или неподдерживаемый WAV\n", tracks[idx].c_str());
    stopPlayback();
    return false;
  }

  i2s.setPins(PIN_BCLK, PIN_LRC, PIN_DIN);
  i2sStarted = i2s.begin(I2S_MODE_STD, w.sampleRate, I2S_DATA_BIT_WIDTH_16BIT,
                         I2S_SLOT_MODE_STEREO);
  if (!i2sStarted) { Serial.println("I2S init FAILED"); stopPlayback(); return false; }

  curInfo = w;
  bytesLeft = w.dataSize;
  curTrack = idx;
  digitalWrite(PIN_LED, HIGH);
  Serial.printf("▶ %d. %s  (%lu Гц, %u бит, %s, %.1f с)\n", idx + 1, tracks[idx].c_str() + 1,
                w.sampleRate, w.bitsPerSample, w.channels == 1 ? "моно" : "стерео",
                (float)w.dataSize / (w.sampleRate * w.channels * w.bitsPerSample / 8));
  return true;
}

// Отправляет в I2S один небольшой кусок текущего трека (~10–30 мс звука),
// чтобы между кусками успевать читать команды из Serial.
void feedAudio() {
  if (bytesLeft == 0) return;

  constexpr size_t FRAMES = 256;
  static uint8_t in[FRAMES * 2 * 2];
  static int16_t out[FRAMES * 2];
  const WavInfo &w = curInfo;
  const size_t bytesPerFrame = w.channels * w.bitsPerSample / 8;
  const int32_t vol = volumePct * 256 / 100;

  size_t want = min((size_t)bytesLeft, FRAMES * bytesPerFrame);
  size_t got = cur.read(in, want);
  size_t frames = got / bytesPerFrame;
  if (frames == 0) bytesLeft = 0;

  for (size_t i = 0; i < frames; i++) {
    int16_t l, r;
    if (w.bitsPerSample == 16) {
      const int16_t *s = (const int16_t *)in;
      l = s[i * w.channels];
      r = w.channels == 2 ? s[i * 2 + 1] : l;
    } else {
      l = ((int16_t)in[i * w.channels] - 128) << 8;
      r = w.channels == 2 ? ((int16_t)in[i * 2 + 1] - 128) << 8 : l;
    }
    out[2 * i]     = (int16_t)((l * vol) >> 8);
    out[2 * i + 1] = (int16_t)((r * vol) >> 8);
  }
  if (frames) i2s.write((uint8_t *)out, frames * 2 * sizeof(int16_t));
  if (bytesLeft) bytesLeft -= min((uint32_t)got, bytesLeft);

  if (bytesLeft == 0) {
    Serial.printf("■ %d. %s — закончился\n", curTrack + 1, tracks[curTrack].c_str() + 1);
    stopPlayback();
  }
}

void setVolume(int pct) {
  volumePct = constrain(pct, 0, 100);
  Serial.printf("Громкость: %d%%\n", volumePct);
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.isEmpty()) return;
  char c = cmd[0];

  if (isDigit(c)) {
    startTrack(cmd.toInt() - 1);
  } else if (c == 's' || c == 'S') {
    if (curTrack >= 0) Serial.println("■ Стоп");
    stopPlayback();
  } else if (c == 'l' || c == 'L') {
    printTracks();
  } else if (c == '+') {
    setVolume(volumePct + 10);
  } else if (c == '-') {
    setVolume(volumePct - 10);
  } else if (c == 'v' || c == 'V') {
    setVolume(cmd.substring(1).toInt());
  } else {
    Serial.printf("Неизвестная команда \"%s\"\n", cmd.c_str());
    printTracks();
  }
}

// Собирает строку из Serial до Enter (\r или \n)
void pollSerial() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (line.length()) handleCommand(line);
      line = "";
    } else if (line.length() < 32) {
      line += ch;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  delay(1000);

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS не смонтирована");
    while (true) delay(1000);
  }
  Serial.printf("LittleFS: занято %u из %u КБ\n",
                LittleFS.usedBytes() / 1024, LittleFS.totalBytes() / 1024);
  scanTracks();
  printTracks();
}

void loop() {
  pollSerial();
  if (bytesLeft) feedAudio();
  else delay(5);
}
