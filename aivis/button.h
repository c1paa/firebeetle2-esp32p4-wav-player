// Buttons of the AIVIS glasses: a press goes to the host as EVENT {"event":"button","press":"short"|"long",...};
// the host (Camera Lab, later the phone) reads the page on "short" and repeats the last text on "long".
// The same events as the ESP-IDF firmware (aivis-capturesys firmware/firebeetle-p4/main/camlab_io.c).
//   GPIO35  BOOT button on the board (pressed = low; only read after start, so its boot role does not matter)
//   GPIO4   external button to GND (the wake button of the ESP-IDF firmware; internal pull-up)
//   GPIO23  external button to GND (internal pull-up)
#pragma once
#include <Arduino.h>

// canDeliver: a host is there and the camera has finished starting; until then a press waits (at most 20 s)
void buttonBegin(bool (*canDeliver)());
