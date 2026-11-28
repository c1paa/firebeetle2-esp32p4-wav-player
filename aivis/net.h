// Wi-Fi (through the on-board ESP32-C6, ESP-Hosted over SDIO: docs/wifi.md) and the TCP link to the host.
// The same design as the ESP-IDF firmware (aivis-capturesys firmware/firebeetle-p4/main/camlab_net.c, docs/link.md):
//   glasses = TCP client; phone / Camera Lab = TCP server on :8790, announced over mDNS as "_aivis._tcp".
//   Host address, in this order: "phone <ip>[:port]" if set; mDNS _aivis._tcp; the Wi-Fi gateway on :8790
//   (the phone's own hotspot: the phone is the gateway).
//   The same AVCL packets as on USB (avcl.cpp sends every packet to both channels).
//
// Commands (text lines, USB or TCP):
//   wifi                     state
//   wifi <ssid> <password>   save and connect. The SSID may contain spaces: the password is the LAST word;
//                            one word = an open network. The password is never echoed, logged or sent back.
//   wifi off | wifi on       switch Wi-Fi off / on (settings stay)
//   wifi forget              erase the network
//   phone                    where the host is looked for
//   phone <ip>[:port]        fixed host address;  phone auto -> mDNS / gateway again
#pragma once
#include <Arduino.h>

// onConnect: called in the network task right after a host connected (send it INFO)
void netBegin(void (*onConnect)());
bool netCommand(const String &cmd, const String &args, String &msg, bool &ok);  // true if it was a net command
String netStateJson();   // "net" object for INFO / ping
const char *netState();  // off / no_config / connecting / no_ap / got_ip / phone
bool netConfigured();    // Wi-Fi is on and has a network
void netKick();          // look for the host now (a button press during an outage)
void netActivity();      // something to do (press, command, speech, frame): the Wi-Fi modem wakes up at once
bool netDozing();        // the modem sleeps between beacons (30 s without anything to do)
int netRssi();           // dBm, 0 when not connected
bool netPowerSave();     // modem sleep allowed (control "power_save", kept)
void netSetPowerSave(bool on);
