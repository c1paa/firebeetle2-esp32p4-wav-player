// Views of the IMX708 (Camera Module 3 / 3 Wide): what part of the sensor goes into the same 1920x1080 RAW10 frame.
//   full       2x2 binned, middle 83 % of the field: the driver's own 1920x1080 mode ("what is around", CM3 reading)
//   crop       every pixel of the middle 1920x1080, no binning: twice the pixels per degree, a quarter of the area.
//              The whole sensor is read out as in the full-resolution mode and the sensor cuts the middle digitally:
//              14 frames/s. Only the cut differs from the 4608x2592 mode Raspberry Pi ships.
//   crop_fast  the same picture, but only the 1080 rows that are needed are read: 28 frames/s. No known driver reads
//              a window without binning, so it is an experiment until compared with "crop" on the board.
// Output size, lanes and link rate are equal in all views: the P4's CSI receiver and ISP stay as they are, only the
// sensor is rewritten while the stream is stopped.
//
// Values: "full" = the driver in the core (mushbraindave/esp_cam_sensor_imx 0.4.0, Apache-2.0); "crop" = mode
// 4608x2592 of the Raspberry Pi Linux driver imx708.c (GPL-2.0), window and grid recomputed. Exposure, gain and frame
// length are not here: the driver owns them (imx708_set_frame_length, V4L2 controls).
// Plain C, no Arduino: tests/test_firmware_c.py in aivis-capturesys compiles it on the Mac.
#pragma once
#include <stdint.h>

enum { IMX708_VIEW_FULL = 0, IMX708_VIEW_CROP, IMX708_VIEW_CROP_FAST, IMX708_VIEWS };

typedef struct {
  uint16_t reg;
  uint8_t val[IMX708_VIEWS];  // full, crop, crop_fast
} imx708_view_reg_t;

#define V16(reg, a, b, c) \
  {(reg), {(uint8_t)((a) >> 8), (uint8_t)((b) >> 8), (uint8_t)((c) >> 8)}}, \
  {(reg) + 1, {(uint8_t)((a) & 255), (uint8_t)((b) & 255), (uint8_t)((c) & 255)}}

static const imx708_view_reg_t imx708_view_regs[] = {
    {0x0307, {0x7A, 0x7C, 0x7C}},        // pixel clock: 585.6 / 595.2 MHz
    V16(0x0342, 7824, 15648, 15648),     // line length, pixels
    V16(0x0346, 0, 0, 756),              // first row read
    V16(0x034A, 2591, 2591, 1835),       // last row read
    V16(0x0408, 192, 1344, 1344),        // cut: x offset (of 2304 binned / 4608 full columns)
    V16(0x040A, 108, 756, 0),            // cut: y offset (of the rows read)
    {0x0900, {0x01, 0x00, 0x00}},        // binning on / off
    {0x0901, {0x22, 0x11, 0x11}},        // 2x2 / 1x1
    {0x0902, {0x08, 0x0A, 0x0A}},
    {0x3200, {0x41, 0x01, 0x01}},        // quad-Bayer: binned / re-mosaiced
    {0x3201, {0x41, 0x01, 0x01}},
    {0x32D5, {0x00, 0x01, 0x01}},
    V16(0x341E, 144, 288, 288),          // grid of the phase-pixel correction: columns read / 16
    V16(0x3420, 108, 216, 90),           // ... rows read / 12
    {0x3CA1, {0x3C, 0x64, 0x64}},        // phase-detect statistics windows
    {0x3CA5, {0x3C, 0x00, 0x00}},
    {0x3CB9, {0x1C, 0x08, 0x08}},
    {0x3CBB, {0x08, 0x00, 0x00}},
    {0x3CBD, {0x1E, 0x3C, 0x3C}},
    {0x3CBF, {0x0A, 0x00, 0x00}},
    {0xC429, {0x02, 0x02, 0x02}},        // re-mosaic "broken line" correction: strength (Raspberry Pi default 2) ...
    {0xC428, {0x01, 0x00, 0x00}},        // ... 0 = on
};
#define IMX708_VIEW_REGS (sizeof imx708_view_regs / sizeof imx708_view_regs[0])

// frame length in lines, and how long a line lasts against "full" (pixels per line / pixel clock)
static const uint16_t imx708_view_frame_lines[IMX708_VIEWS] = {2672, 2672, 1336};
static const float imx708_view_line_ratio[IMX708_VIEWS] = {
    1.0f, (15648.0f / 595.2f) / (7824.0f / 585.6f), (15648.0f / 595.2f) / (7824.0f / 585.6f)};

// horizontal field of the 1920-column frame, degrees: columns x 1.4 um (x2 binned) against the focal length, scaled to
// the field Raspberry Pi gives for all 4608 columns (CM3 66, Wide 102); docs/camera-quality.md, part 6
static const float imx708_view_hfov[2][2] = {{56.8f, 30.3f}, {91.6f, 54.5f}};  // [wide lens][crop]
