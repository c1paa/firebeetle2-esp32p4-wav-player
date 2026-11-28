#include "net.h"

#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>

#include "avcl.h"
#include "lwip/sockets.h"

#define PORT_DEFAULT 8790
#define CONNECT_MS 2000
#define SEND_TIMEOUT_S 3  // a host that stops reading for 3 s is dropped (a frame must not hang the board)

static Preferences s_prefs;
static String s_ssid, s_pass, s_phone;  // s_phone: "" = auto
static String s_lastHost;                // "ip:port" that worked last time: tried first (no mDNS wait after a restart)
static bool s_on = true;
static volatile const char *s_state = "off";
static volatile bool s_restart = false;  // settings changed: start Wi-Fi again
static volatile bool s_kick = false;     // host address changed: drop the link, look again
static String s_hostIp;                  // where we are connected (for "phone" / INFO)
static int s_hostPort;
static String s_how;                     // fixed / mdns / gateway
static void (*s_onConnect)();

const char *netState() { return (const char *)s_state; }

static void load() {
  s_prefs.begin("aivis_net", true);
  s_ssid = s_prefs.getString("ssid", "");
  s_pass = s_prefs.getString("pass", "");
  s_phone = s_prefs.getString("phone", "");
  s_on = s_prefs.getBool("on", true);
  s_lastHost = s_prefs.getString("last", "");
  s_prefs.end();
}

static void save() {
  s_prefs.begin("aivis_net", false);
  s_prefs.putString("ssid", s_ssid);
  s_prefs.putString("pass", s_pass);
  s_prefs.putString("phone", s_phone);
  s_prefs.putBool("on", s_on);
  s_prefs.end();
}

String netStateJson() {
  String j = String("{\"state\":\"") + netState() + "\",\"ssid\":\"" + jsonEscape(s_ssid) + "\"";
  if (WiFi.status() == WL_CONNECTED)
    j += String(",\"ip\":\"") + WiFi.localIP().toString() + "\",\"rssi\":" + WiFi.RSSI() + ",\"channel\":" +
         WiFi.channel();
  if (s_hostIp.length()) j += ",\"host\":\"" + s_hostIp + ":" + s_hostPort + "\",\"found_by\":\"" + s_how + "\"";
  j += String(",\"phone\":\"") + (s_phone.length() ? s_phone : "auto") + "\"}";
  return j;
}

static void event(const char *state) {
  if (strcmp((const char *)s_state, state) == 0) return;
  s_state = state;
  avclLog("сеть: %s", state);
  avclSendJson(AVCL_EVENT, String("{\"event\":\"net\",\"state\":\"") + state + "\"}");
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
    if (fd >= 0) s_hostIp = ip.toString(), s_hostPort = port, s_how = "fixed";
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
        s_hostIp = ip.toString(), s_hostPort = port, s_how = "last";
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
      s_hostIp = ip.toString(), s_hostPort = port, s_how = "mdns";
      return fd;
    }
  }
  IPAddress gw = WiFi.gatewayIP();
  if ((uint32_t)gw) {
    int fd = tcpConnect(gw, PORT_DEFAULT);
    if (fd >= 0) {
      s_hostIp = gw.toString(), s_hostPort = PORT_DEFAULT, s_how = "gateway";
      return fd;
    }
  }
  return -1;
}

static void netTask(void *) {
  static const int WIFI_RETRY_S[] = {1, 2, 4, 8, 15, 30};  // as in the ESP-IDF firmware (net_policy.c)
  static const int HOST_RETRY_S[] = {1, 2, 4, 8, 15, 30};
  int wifiTry = 0, hostTry = 0;
  bool started = false, mdns = false;
  uint32_t wifiSince = 0, nextHost = 0;
  for (;;) {
    if (s_restart) {
      s_restart = false;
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
        WiFi.begin(s_ssid.c_str(), s_pass.length() ? s_pass.c_str() : nullptr);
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
      if (!mdns) mdns = MDNS.begin("aivis-glasses");
      nextHost = 0;
    }
    if (millis() < nextHost) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    s_hostIp = "";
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
      s_prefs.begin("aivis_net", false);
      s_prefs.putString("last", hp);
      s_prefs.end();
    }
    avclAttachSocket(fd);
    avclLog("сеть: подключился к %s:%d (%s)", s_hostIp.c_str(), s_hostPort, s_how.c_str());
    event("phone");
    if (s_onConnect) s_onConnect();
    uint8_t buf[1024];
    while (avclSocketUp(fd) && !s_kick && !s_restart && WiFi.status() == WL_CONNECTED) {
      int n = recv(fd, buf, sizeof buf, 0);
      if (n > 0) avclFeedRemote(buf, n);
      else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) break;  // closed by the host / broken
    }
    avclDetachSocket(fd);
    close(fd);
    avclLog("сеть: связь с %s потеряна", s_hostIp.c_str());
    s_hostIp = "";
    event(WiFi.status() == WL_CONNECTED ? "got_ip" : "connecting");
    nextHost = millis() + 1000;
  }
}

void netBegin(void (*onConnect)()) {
  s_onConnect = onConnect;
  load();
  // 8 KB: WiFi / mDNS / lwIP calls; core 0 next to the USB reader, the camera works on core 1
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 4, nullptr, 0);
}

bool netCommand(const String &cmd, const String &args, String &msg, bool &ok) {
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
