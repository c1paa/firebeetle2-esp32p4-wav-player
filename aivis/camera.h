// Camera of the AIVIS glasses: Raspberry Pi Camera Module 3 (Sony IMX708) on the CSI connector J1.
// Frames through the Arduino core's ESP_Video (esp_video + the IMX708 driver mushbraindave/esp_cam_sensor_imx).
// The Arduino build has no IMX708 tuning (auto exposure / white balance) and no focus-motor driver, so, as in the
// ESP-IDF firmware, we do it ourselves: exposure by the paper in the centre of the frame, focus by contrast with
// the DW9807 lens motor written directly over I2C. Pictures go out as hardware JPEG.
#pragma once
#include <Arduino.h>

bool camBegin();                  // I2C, sensor, capture, focus motor, JPEG engine
bool camReady();
const String &camError();         // why the camera is not ready
String camSensorJson();           // "sensor" object for INFO

bool camGrab(uint32_t timeoutMs = 500);  // the next frame becomes the current one (the previous goes back)
void camDrop(int frames);         // skip frames (after an exposure / lens change)
uint32_t camWidth();
uint32_t camHeight();

// JPEG of the current frame; the bytes stay valid until the next call
bool camJpeg(int quality, const uint8_t **data, size_t *size, uint32_t *ms);

// centre-zone statistics of the current frame (green channel, 0..255)
float camZoneP90();
float camSharpness();

// controls (the values the host sees in INFO / STATE)
bool camSetExposureUs(int us);
bool camSetGain(float g);
bool camSetFocus(int pos);        // 0..1023, DW9807
int camExposureUs();
float camGain();
int camFocus();
bool camAutoExposureStep();       // one step towards paper white in the centre; true when settled (or at its limit)
bool camExposureMaxed();          // the last step wanted more light than the sensor can give (too dark)

// Views: "full" = the whole field (binned 2x2), "crop" = the middle of the sensor pixel for pixel, "crop_fast" = the
// same at twice the rate, experimental (imx708_view.h). Stops and starts the stream: main loop only.
bool camSetView(const String &name, String &msg);
const char *camView();
bool camWide();                   // Camera Module 3 Wide (else the standard lens)

struct AfResult {
  int pos;
  float sharp;
  int ms;
  int points;
  const char *kind;  // quick / full
};
AfResult camFocusScan();          // contrast search, starts from the last good position (kept across restarts)
void camSkipFocus(const char *why);  // no search (too dark): the lens stays, the result says why
AfResult camLastFocus();

String camControlsJson();         // "controls" array for INFO
String camStateJson();            // current values for STATE
int camJpegQuality();             // control jpeg_q: quality of snapshots
bool camSetControl(const String &name, const String &value, String &msg);

// Around every flash write (settings, firmware update): the camera stream is stopped and started again - a frame
// interrupt during a flash erase resets the board in this core (camera.cpp, 29.11). Only the main loop touches the
// stream: other tasks wait for it (camService() in loop()). Nested calls from the main loop are fine.
void camSetLoopTask();  // in setup(): the task that owns the frames
void camService();      // in loop(): open a flash window another task asked for
void camFlashBegin();
void camFlashEnd();
struct FlashGuard {
  FlashGuard() { camFlashBegin(); }
  ~FlashGuard() { camFlashEnd(); }
};
