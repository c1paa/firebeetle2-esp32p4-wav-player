#include "speech_dsp.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define HP_HZ 450.0f
#define PEAK_HZ 2500.0f
#define PEAK_DB 4.0f
#define COMP_THR_DB -30.0f
#define COMP_RATIO 3.0f
#define COMP_KNEE_DB 6.0f
#define COMP_ATTACK_MS 3.0f
#define COMP_RELEASE_MS 60.0f
#define RMS_MS 5.0f
// Make-up gain, chosen on `say` voices (aivis-capturesys tests/test_speech_dsp.py, 29.11): loudness of what the
// speaker can play (above 500 Hz) at the same clean -5 dBFS peak, against the plain voice: 10 dB +5.6 / +4.2,
// 12 dB +7.1 / +5.0, 14 dB +8.0 / +5.6, 16 dB +8.7 / +6.0 (Milena / Samantha). Little more past 14, more limiting.
#ifndef MAKEUP_DB
#define MAKEUP_DB 14.0f
#endif
#define LIM_CEIL 0.5623f // -5 dBFS
#define LIM_RELEASE_MS 50.0f

static float coef(float ms) { return expf(-1.0f / (ms * 0.001f * SDSP_RATE)); }

// RBJ audio-EQ cookbook
static void highpass(sdsp_biquad *b, float hz, float q) {
  float w = 2.0f * (float)M_PI * hz / SDSP_RATE, c = cosf(w), al = sinf(w) / (2.0f * q), a0 = 1.0f + al;
  b->b0 = (1.0f + c) / 2.0f / a0;
  b->b1 = -(1.0f + c) / a0;
  b->b2 = (1.0f + c) / 2.0f / a0;
  b->a1 = -2.0f * c / a0;
  b->a2 = (1.0f - al) / a0;
}

static void peaking(sdsp_biquad *b, float hz, float q, float db) {
  float A = powf(10.0f, db / 40.0f), w = 2.0f * (float)M_PI * hz / SDSP_RATE, c = cosf(w), al = sinf(w) / (2.0f * q);
  float a0 = 1.0f + al / A;
  b->b0 = (1.0f + al * A) / a0;
  b->b1 = -2.0f * c / a0;
  b->b2 = (1.0f - al * A) / a0;
  b->a1 = -2.0f * c / a0;
  b->a2 = (1.0f - al / A) / a0;
}

static inline float run(sdsp_biquad *b, float x) {  // transposed direct form II
  float y = b->b0 * x + b->z1;
  b->z1 = b->b1 * x - b->a1 * y + b->z2;
  b->z2 = b->b2 * x - b->a2 * y;
  return y;
}

void sdsp_reset(sdsp_state *s) {
  s->hp1.z1 = s->hp1.z2 = s->hp2.z1 = s->hp2.z2 = s->peak.z1 = s->peak.z2 = 0.0f;
  s->env = 0.0f;
  s->comp_db = 0.0f;
  s->lim_gain = 1.0f;
  memset(s->delay, 0, sizeof s->delay);
  memset(s->peakwin, 0, sizeof s->peakwin);
  s->pos = 0;
}

void sdsp_init(sdsp_state *s, int enabled) {
  memset(s, 0, sizeof *s);
  s->enabled = enabled;
  highpass(&s->hp1, HP_HZ, 0.5412f);  // 4th-order Butterworth = two 2nd-order sections with these Q
  highpass(&s->hp2, HP_HZ, 1.3066f);
  peaking(&s->peak, PEAK_HZ, 1.0f, PEAK_DB);
  s->makeup = powf(10.0f, MAKEUP_DB / 20.0f);
  s->volume = 1.0f;
  sdsp_reset(s);
}

void sdsp_set_volume(sdsp_state *s, int percent) {
  if (percent <= 0) {
    s->volume = 0.0f;
    return;
  }
  if (percent > 100) percent = 100;
  s->volume = powf(10.0f, (-30.0f * (1.0f - percent / 100.0f)) / 20.0f);
}

void sdsp_process(sdsp_state *s, int16_t *pcm, int n) {
  if (!s->enabled) {
    for (int i = 0; i < n; i++) {
      float y = pcm[i] * s->volume;
      pcm[i] = (int16_t)(y > 32767.0f ? 32767.0f : (y < -32768.0f ? -32768.0f : y));
    }
    return;
  }
  const float rms_k = coef(RMS_MS), att = coef(COMP_ATTACK_MS), rel = coef(COMP_RELEASE_MS);
  const float lim_rel = coef(LIM_RELEASE_MS);
  for (int i = 0; i < n; i++) {
    float x = pcm[i] / 32768.0f;
    x = run(&s->hp1, x);
    x = run(&s->hp2, x);
    x = run(&s->peak, x);
    // compressor: soft-knee gain computer on the RMS level, smoothed with attack / release
    s->env = rms_k * s->env + (1.0f - rms_k) * x * x;
    float lev = 10.0f * log10f(s->env + 1e-12f), over = lev - COMP_THR_DB, want = 0.0f;
    if (over > COMP_KNEE_DB / 2.0f) {
      want = over * (1.0f / COMP_RATIO - 1.0f);
    } else if (over > -COMP_KNEE_DB / 2.0f) {
      float k = over + COMP_KNEE_DB / 2.0f;
      want = (1.0f / COMP_RATIO - 1.0f) * k * k / (2.0f * COMP_KNEE_DB);
    }
    float c = want < s->comp_db ? att : rel;  // more reduction: attack; less: release
    s->comp_db = c * s->comp_db + (1.0f - c) * want;
    x *= powf(10.0f, s->comp_db / 20.0f) * s->makeup * s->volume;
    // limiter with look-ahead: the output is delayed by 3 ms, the gain already knows the peak coming in that time
    s->delay[s->pos] = x;
    s->peakwin[s->pos] = fabsf(x);
    s->pos = (s->pos + 1) % SDSP_LOOKAHEAD;
    float peak = 0.0f;
    for (int k = 0; k < SDSP_LOOKAHEAD; k++)
      if (s->peakwin[k] > peak) peak = s->peakwin[k];
    float need = peak > LIM_CEIL ? LIM_CEIL / peak : 1.0f;
    s->lim_gain = need < s->lim_gain ? need : lim_rel * s->lim_gain + (1.0f - lim_rel) * need;
    float y = s->delay[s->pos] * s->lim_gain * 32768.0f;  // the oldest sample: SDSP_LOOKAHEAD behind
    pcm[i] = (int16_t)(y > 32767.0f ? 32767.0f : (y < -32768.0f ? -32768.0f : y));
  }
}
