// Microphone of the glasses: 16 kHz 16-bit mono to the host in AUDIO packets {"kind":"mic","rate":16000,"seq":n},
// 20 ms each, only while the host asked ("mic on"): the host recognises voice commands («прочитай», «повтори»,
// «громче», «стоп»...; aivis-capturesys capturesys/voice.py, the phone app). Same packets as the ESP-IDF firmware.
//   pdm  the board's own PDM microphone (CLK GPIO12, DATA GPIO9) on I2S0 - nothing to solder (default)
//   i2s  ICS-43434 (Adafruit 6049) on P1: SCK GPIO28, WS GPIO29, SD GPIO30, SEL to GND, on I2S2 (plan, stage 2)
#pragma once
#include <Arduino.h>

bool micBegin();                 // reads the saved source; the channel is created at the first "mic on"
bool micCommand(const String &args, uint8_t ch, String &msg);  // "on" | "off" | "pdm" | "i2s" | "gain N"
bool micOn();
String micSource();
