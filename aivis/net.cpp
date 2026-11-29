#include "net.h"

#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>

#include "audio.h"
#include "avcl.h"
#include "camera.h"
#include "lwip/sockets.h"

#define PORT_DEFAULT 8790
#define CONNECT_MS 2000
#define SEND_TIMEOUT_S 3  // a host that stops reading for 3 s is dropped (a frame must not hang the board)
#define HEARTBEAT_MS 15000  // a host that sent nothing for 15 s is gone (Mac asleep, phone left: no FIN ever comes)
#define ALERT_AFTER_MS 5000 // the link was up and stays down this long: double tone + "Нет связи" (once an outage)
#define DOZE_AFTER_MS 30000 // nothing to do this long: the Wi-Fi modem sleeps between beacons (power research 29.11)

static Preferences s_prefs;
static String s_ssid, s_pass, s_phone;  // s_phone: "" = auto
static String s_lastHost;                // "ip:port" that worked last time ON THIS NETWORK: tried first
static SemaphoreHandle_t s_strLock;      // the Strings above change in the network task and are read by the main loop
static bool s_on = true;
static volatile const char *s_state = "off";
static volatile bool s_restart = false;  // settings changed: start Wi-Fi again
static volatile bool s_kick = false;     // host address changed: drop the link, look again
static String s_hostIp;                  // where we are connected (for "phone" / INFO)
static int s_hostPort;
static String s_how;                     // fixed / mdns / gateway
static void (*s_onConnect)();

const char *netState() { return (const char *)s_state; }

bool netConfigured() { return s_on && s_ssid.length() > 0; }

// Wi-Fi modem sleep between presses (power research 29.11, aivis-capturesys docs/research-2026-11-29.md part 4):
// the C6 draws ~78 mA awake and ~27.5 mA in modem sleep (DTIM1). Awake again at once on anything to do: a press,
// a command, speech, a frame. Sending is not delayed by modem sleep; what the host sends waits up to one beacon
// interval, so the modem wakes BEFORE the answer is needed (the press wakes it, the host's "snap" then comes at
// once). Never asleep while a frame goes out: modem sleep made a 300 KB frame take 2.1 s instead of 0.35 s.
static volatile uint32_t s_lastActive;
static volatile bool s_dozing, s_psAllowed = true;
static SemaphoreHandle_t s_psLock;

static void setDoze(bool doze) {
  if (!s_psLock) return;
  xSemaphoreTake(s_psLock, portMAX_DELAY);
  if (doze != s_dozing && WiFi.status() == WL_CONNECTED) {
    WiFi.setSleep(doze);
    s_dozing = doze;
  }
  xSemaphoreGive(s_psLock);
}

void netActivity() {
  s_lastActive = millis();
  if (s_dozing) setDoze(false);
}

bool netDozing() { return s_dozing; }

int netRssi() { return WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0; }
bool netPowerSave() { return s_psAllowed; }

void netSetPowerSave(bool on) {
  s_psAllowed = on;
  FlashGuard g;  // camera.h: no camera frame during a flash write
  Preferences p;
  p.begin("aivis_net", false);
  p.putBool("ps", on);
  p.end();
  if (!on) netActivity();
}

// a button press during an outage: look for the host now instead of after the back-off pause
static volatile bool s_retryNow;
void netKick() { s_retryNow = true; }

static void load() {
  s_prefs.begin("aivis_net", true);
  s_ssid = s_prefs.getString("ssid", "");
  s_pass = s_prefs.getString("pass", "");
  s_phone = s_prefs.getString("phone", "");
  s_on = s_prefs.getBool("on", true);
  s_prefs.end();
  s_lastHost = "";
}

// the last good host is kept per network: another network (school Wi-Fi -> phone hotspot) has other addresses, and
// trying the old one first costs a 2 s connect timeout (power research 29.11)
static String lastKey() {
  uint32_t h = 2166136261u;  // FNV-1a of the SSID: Preferences keys are at most 15 characters
  for (size_t i = 0; i < s_ssid.length(); i++) h = (h ^ (uint8_t)s_ssid[i]) * 16777619u;
  char k[16];
  snprintf(k, sizeof k, "last%08x", (unsigned)h);
  return k;
}

static void loadLastHost() {
  s_prefs.begin("aivis_net", true);
  s_lastHost = s_prefs.getString(lastKey().c_str(), "");
  if (!s_lastHost.length()) s_lastHost = s_prefs.getString("last", "");  // 0.5.0 kept one for all networks
  s_prefs.end();
}

static void save() {
  FlashGuard g;  // camera.h: no camera frame during a flash write
  s_prefs.begin("aivis_net", false);
  s_prefs.putString("ssid", s_ssid);
  s_prefs.putString("pass", s_pass);
  s_prefs.putString("phone", s_phone);
  s_prefs.putBool("on", s_on);
  s_prefs.end();
}

String netStateJson() {
  if (!s_strLock) return "{\"state\":\"off\",\"note\":\"стартует после камеры\"}";  // before netBegin
  xSemaphoreTakeRecursive(s_strLock, portMAX_DELAY);
  String j = String("{\"state\":\"") + netState() + "\",\"ssid\":\"" + jsonEscape(s_ssid) + "\"";
  if (WiFi.status() == WL_CONNECTED)
    j += String(",\"ip\":\"") + WiFi.localIP().toString() + "\",\"rssi\":" + WiFi.RSSI() + ",\"channel\":" +
         WiFi.channel();
  if (s_hostIp.length()) j += ",\"host\":\"" + s_hostIp + ":" + s_hostPort + "\",\"found_by\":\"" + s_how + "\"";
  j += String(",\"phone\":\"") + (s_phone.length() ? s_phone : "auto") + "\"}";
  xSemaphoreGiveRecursive(s_strLock);
  return j;
}

static void event(const char *state) {
  if (strcmp((const char *)s_state, state) == 0) return;
  s_state = state;
  avclLog("сеть: %s", state);
  avclSendJson(AVCL_EVENT, String("{\"event\":\"net\",\"state\":\"") + state + "\"}");
}

static void setHost(const IPAddress &ip, int port, const char *how) {
  xSemaphoreTakeRecursive(s_strLock, portMAX_DELAY);
  s_hostIp = ip.toString();
  s_hostPort = port;
  s_how = how;
  xSemaphoreGiveRecursive(s_strLock);
}

// one TCP connection attempt with a time limit; returns the socket or -1
static int tcpConnect(IPAddress ip, int port) {
  int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (fd < 0) return -1;
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = (uint32_t)ip;
  int fl = fcntl(fd, F_GETFL, 0);
  fcntl(fd, F_SETFL, fl | O_NONBLOCK);
  int r = connect(fd, (sockaddr *)&a, sizeof a);
  if (r < 0 && errno == EINPROGRESS) {
    fd_set w;
    FD_ZERO(&w);
    FD_SET(fd, &w);
    timeval tv = {CONNECT_MS / 1000, (CONNECT_MS % 1000) * 1000};
    r = select(fd + 1, nullptr, &w, nullptr, &tv) == 1 ? 0 : -1;
    if (r == 0) {
      int err = 0;
      socklen_t l = sizeof err;
      getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &l);
      if (err) r = -1;
    }
  }
  if (r < 0) {
    close(fd);
    return -1;
  }
  fcntl(fd, F_SETFL, fl);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);  // short command replies go out at once
  setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
  timeval st = {SEND_TIMEOUT_S, 0};
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &st, sizeof st);
  timeval rt = {0, 200000};  // recv wakes up 5 times a second to see settings changes
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rt, sizeof rt);
  return fd;
}

// the host: fixed address, else mDNS _aivis._tcp, else the gateway
static int findHost() {
  if (s_phone.length()) {
    int c = s_phone.indexOf(':');
    IPAddress ip;
    if (!ip.fromString(c < 0 ? s_phone : s_phone.substring(0, c))) return -1;
    int port = c < 0 ? PORT_DEFAULT : s_phone.substring(c + 1).toInt();
    int fd = tcpConnect(ip, port);
    if (fd >= 0) setHost(ip, port, "fixed");
    return fd;
  }
  // 28.11: after a restart mDNS found Camera Lab only after ~30 s of retries; the last address answers at once
  if (s_lastHost.length()) {
    int c = s_lastHost.indexOf(':');
    IPAddress ip;
    if (c > 0 && ip.fromString(s_lastHost.substring(0, c))) {
      int port = s_lastHost.substring(c + 1).toInt();
      int fd = tcpConnect(ip, port);
      if (fd >= 0) {
        setHost(ip, port, "last");
        return fd;
      }
    }
  }
  int n = MDNS.queryService("aivis", "tcp");
  for (int i = 0; i < n; i++) {
    IPAddress ip = MDNS.address(i);
    int port = MDNS.port(i);
    if ((uint32_t)ip == 0) continue;
    int fd = tcpConnect(ip, port);
    if (fd >= 0) {
      setHost(ip, port, "mdns");
      return fd;
    }
  }
  IPAddress gw = WiFi.gatewayIP();
  if ((uint32_t)gw) {
    int fd = tcpConnect(gw, PORT_DEFAULT);
    if (fd >= 0) {
      setHost(gw, PORT_DEFAULT, "gateway");
      return fd;
    }
  }
  return -1;
}

static void netTask(void *) {
  static const int WIFI_RETRY_S[] = {1, 2, 4, 8, 15, 30};  // as in the ESP-IDF firmware (net_policy.c)
  static const int HOST_RETRY_S[] = {1, 2, 4, 8, 15, 30};
  int wifiTry = 0, hostTry = 0;
  bool started = false, mdns = false, wasUp = false, alerted = false;
  uint32_t wifiSince = 0, nextHost = 0, downSince = 0;
  loadLastHost();
  for (;;) {
    // the link was up and has been down for 5 s, and no USB host is here either: the user hears it (once per outage;
    // a press during an outage says it again: button.cpp)
    if (wasUp && !alerted && downSince && millis() - downSince > ALERT_AFTER_MS && !avclHostAlive(AVCL_USB)) {
      alerted = true;
      avclLog("сеть: связи нет %d с — сигнал «Нет связи»", ALERT_AFTER_MS / 1000);
      audioAlertNoLink();
    }
    if (s_restart) {
      s_restart = false;
      loadLastHost();
      if (started) WiFi.disconnect(true);
      started = false;
      wifiTry = 0;
    }
    if (!s_on || !s_ssid.length()) {
      if (started) WiFi.disconnect(true), started = false;
      event(s_on ? "no_config" : "off");
      vTaskDelay(pdMS_TO_TICKS(300));
      continue;
    }
    if (WiFi.status() != WL_CONNECTED) {
      uint32_t wait = WIFI_RETRY_S[min(wifiTry, 5)] * 1000 + 8000;  // 8 s to join, then the pause
      if (!started || millis() - wifiSince > wait) {
        if (started) wifiTry++;
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(false);  // we retry ourselves, with pauses
        xSemaphoreTakeRecursive(s_strLock, portMAX_DELAY);
        String ssid = s_ssid, pass = s_pass;  // "wifi <ssid> <pass>" may change them meanwhile (main loop)
        xSemaphoreGiveRecursive(s_strLock);
        WiFi.begin(ssid.c_str(), pass.length() ? pass.c_str() : nullptr);
        started = true;
        wifiSince = millis();
        event(wifiTry ? "no_ap" : "connecting");
      }
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    if (strcmp((const char *)s_state, "got_ip") && strcmp((const char *)s_state, "phone")) {
      wifiTry = 0;
      avclLog("Wi-Fi: %s, адрес %s, сигнал %d дБм, канал %d", s_ssid.c_str(), WiFi.localIP().toString().c_str(),
              (int)WiFi.RSSI(), (int)WiFi.channel());
      event("got_ip");
      // Modem sleep off while connected: with it (the Arduino default) a 300 KB frame once took 2.1 s instead of
      // 0.35 s (28.11, school Wi-Fi) - lost packets wait for lwIP's retransmit timer, and the host gave up on the
      // third frame. Costs current; sleep between presses comes with the battery work.
      WiFi.setSleep(false);
      s_dozing = false;
      s_lastActive = millis();
      if (!mdns) mdns = MDNS.begin("aivis-glasses");
      nextHost = 0;
    }
    if (s_retryNow) {
      s_retryNow = false;
      nextHost = millis();
      hostTry = 0;
    }
    if ((int32_t)(millis() - nextHost) < 0) {  // wraps safely after 49 days
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    xSemaphoreTakeRecursive(s_strLock, portMAX_DELAY);
    s_hostIp = "";
    xSemaphoreGiveRecursive(s_strLock);
    int fd = findHost();
    if (fd < 0) {
      nextHost = millis() + HOST_RETRY_S[min(hostTry++, 5)] * 1000;
      continue;
    }
    hostTry = 0;
    s_kick = false;
    String hp = s_hostIp + ":" + s_hostPort;
    if (hp != s_lastHost) {
      s_lastHost = hp;
      FlashGuard g;  // camera.h: no camera frame during a flash write
      s_prefs.begin("aivis_net", false);
      s_prefs.putString(lastKey().c_str(), hp);
      s_prefs.end();
    }
    avclAttachSocket(fd);
    avclLog("сеть: подключился к %s:%d (%s)", s_hostIp.c_str(), s_hostPort, s_how.c_str());
    event("phone");
    wasUp = true;
    alerted = false;
    downSince = 0;
    if (s_onConnect) s_onConnect();
    uint8_t buf[1024];
    const char *why = "компьютер закрыл связь";
    while (avclSocketUp(fd) && !s_kick && !s_restart && WiFi.status() == WL_CONNECTED) {
      if (audioBusy()) s_lastActive = millis();  // speech playing counts as work
      if (s_psAllowed && !s_dozing && millis() - s_lastActive > DOZE_AFTER_MS) {
        setDoze(true);
        avclLog("сеть: %d с без дела — модем Wi-Fi спит между маяками (проснётся по нажатию / команде)",
                DOZE_AFTER_MS / 1000);
      }
      int n = recv(fd, buf, sizeof buf, 0);
      if (n > 0) {
        avclFeedRemote(buf, n);
      } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
        break;  // closed by the host / broken
      } else if (avclSinceRx(AVCL_TCP) > HEARTBEAT_MS) {
        // a half-open connection (the Mac slept, the phone left the network): TCP's own keepalive would take
        // 2 hours (lwIP default), and until then every press went nowhere (failure review 29.11)
        why = "компьютер молчит 15 с";
        break;
      }
    }
    if (!avclSocketUp(fd)) why = "отправка не прошла";
    avclDetachSocket(fd);
    close(fd);
    avclLog("сеть: связь с %s потеряна (%s)", s_hostIp.c_str(), why);
    downSince = millis();
    xSemaphoreTakeRecursive(s_strLock, portMAX_DELAY);
    s_hostIp = "";
    xSemaphoreGiveRecursive(s_strLock);
    event(WiFi.status() == WL_CONNECTED ? "got_ip" : "connecting");
    nextHost = millis() + 1000;
  }
}

void netBegin(void (*onConnect)()) {
  s_onConnect = onConnect;
  s_strLock = xSemaphoreCreateRecursiveMutex();
  s_psLock = xSemaphoreCreateMutex();
  s_lastActive = millis();
  load();
  Preferences p;
  p.begin("aivis_net", true);
  s_psAllowed = p.getBool("ps", true);
  p.end();
  // 8 KB: WiFi / mDNS / lwIP calls; core 0 next to the USB reader, the camera works on core 1
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 4, nullptr, 0);
}

static bool netCommandLocked(const String &cmd, const String &args, String &msg, bool &ok);

bool netCommand(const String &cmd, const String &args, String &msg, bool &ok) {
  if (!s_strLock) {
    ok = false;
    msg = "сеть ещё не запущена (стартует после камеры)";
    return cmd == "wifi" || cmd == "phone";
  }
  xSemaphoreTakeRecursive(s_strLock, portMAX_DELAY);
  bool r = netCommandLocked(cmd, args, msg, ok);
  xSemaphoreGiveRecursive(s_strLock);
  return r;
}

static bool netCommandLocked(const String &cmd, const String &args, String &msg, bool &ok) {
  ok = true;
  if (cmd == "wifi") {
    if (!args.length()) {
      msg = netStateJson();
    } else if (args == "off" || args == "on") {
      s_on = args == "on";
      save();
      s_restart = true;
      msg = String("Wi-Fi ") + (s_on ? "включён" : "выключен");
    } else if (args == "forget") {
      s_ssid = s_pass = "";
      save();
      s_restart = true;
      msg = "сеть забыта";
    } else {
      int sp = args.lastIndexOf(' ');
      s_ssid = sp < 0 ? args : args.substring(0, sp);
      s_pass = sp < 0 ? "" : args.substring(sp + 1);
      s_ssid.trim();
      if (s_ssid.length() > 32 || s_pass.length() > 64 || (s_pass.length() && s_pass.length() < 8)) {
        load();  // back to what was saved
        ok = false;
        msg = "сеть: имя до 32 символов, пароль 8–64 (или без пароля для открытой сети)";
        return true;
      }
      s_on = true;
      save();
      s_restart = true;
      msg = "сеть «" + s_ssid + "» сохранена, подключаюсь" + (s_pass.length() ? " (пароль сохранён)" : " (без пароля)");
    }
    return true;
  }
  if (cmd == "phone") {
    if (!args.length()) {
      msg = String("компьютер / телефон: ") + (s_phone.length() ? s_phone : "auto (mDNS _aivis._tcp, потом шлюз)") +
            (s_hostIp.length() ? ", сейчас " + s_hostIp + ":" + s_hostPort + " (" + s_how + ")" : ", не подключён");
      return true;
    }
    IPAddress ip;
    int c = args.indexOf(':');
    if (args != "auto" && !ip.fromString(c < 0 ? args : args.substring(0, c))) {
      ok = false;
      msg = "формат: phone <ip>[:порт] или phone auto";
      return true;
    }
    s_phone = args == "auto" ? "" : args;
    save();
    s_kick = true;
    msg = "адрес: " + (s_phone.length() ? s_phone : String("auto"));
    return true;
  }
  return false;
}
