// Speaker of the AIVIS glasses: Adafruit MAX98357A I2S amplifier (product 3006) + 8 ohm speaker.
// The host (Camera Lab) synthesises speech and streams it as text lines; the board only plays it.
// The same code and commands as the ESP-IDF firmware (aivis-capturesys firmware/firebeetle-p4/main/camlab_audio.c),
// which was checked on this board with this amplifier.
//
//   FireBeetle P1      MAX98357A
//   GPIO48        ->   BCLK
//   GPIO49        ->   LRC
//   GPIO50        ->   DIN
//   GPIO52        ->   SD   (low = shutdown, high = on; without the wire the module's own pull-up keeps it on)
//   3V3 / GND     ->   Vin / GND
//
// Host commands:
//   tone <hz> <ms>   test tone
//   pcm <base64>     16 kHz 16-bit signed little-endian mono, appended to the queue (4 s)
//   pcm_stop         drop what is queued
//   set volume N     15..100 % (dB scale), kept across restarts;  set dsp 0|1  speech processing off / on
#pragma once
#include <Arduino.h>

#define AUDIO_RATE 16000

bool audioBegin();
bool audioReady();
bool audioBusy();                 // playing or queued
void audioSetVolume(int percent); // 15..100 % = -25.5..0 dB, saved in Preferences
int audioVolume();
bool audioPlay(const void *pcm, size_t bytes, uint32_t waitMs = 1000);
void audioStop();
void audioTone(int hz, int ms);  // queued after what is playing
void audioAlertNoLink();         // two beeps + the recorded "Нет связи с телефоном" (docs/link.md)
bool audioDsp();                 // speech processing for the small speaker (speech_dsp.h) on?
void audioSetDsp(bool on);       // saved; `set dsp 0` to compare by ear
// "pcm" / "pcm_stop" / "tone": true if `cmd` was one of them; err is set on failure, msg gets a reply text
bool audioCommand(const String &cmd, const char *args, String &err, String &msg);
