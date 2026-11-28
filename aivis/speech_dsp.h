// Speech processing for the glasses' tiny speaker (Ole Wolff OWS-111535W50A-8: 11x15 mm, resonance 1 kHz) behind a
// MAX98357A on 3.3 V (clean up to about -4.3 dBFS). Plain C: the same file runs on the P4 and, in the tests of
// aivis-capturesys (tests/test_speech_dsp.py), on the Mac. Why each stage: aivis-capturesys docs/research-2026-11-29.md.
//
//   high-pass 450 Hz (4th-order Butterworth)  the speaker plays nothing below ~500 Hz; 73-88 % of a voice's energy
//                                             is there and only eats the headroom
//   presence +4 dB at 2.5 kHz (Q 1)           the 1-4 kHz bands carry most of intelligibility (ANSI S3.5)
//   compressor -30 dBFS, 3:1, 3 / 60 ms       quiet syllables up, loud ones down (+4-5 dB SNR in the Hurricane test)
//   make-up gain, then the volume (dB)        the volume is applied BEFORE the limiter, so 100 % does not clip
//   limiter -5 dBFS, 3 ms look-ahead          the amplifier has no limiter of its own
//
// Not checked by ear yet: switch it off with `set dsp 0` to compare.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SDSP_RATE 16000
#define SDSP_LOOKAHEAD 48  // 3 ms at 16 kHz

typedef struct {
  float b0, b1, b2, a1, a2, z1, z2;
} sdsp_biquad;

typedef struct {
  int enabled;
  sdsp_biquad hp1, hp2, peak;
  float env;         // compressor: mean square of the input (RMS detector)
  float comp_db;     // compressor: smoothed gain change, dB (<= 0)
  float makeup;      // linear
  float volume;      // linear, set by sdsp_set_volume
  float lim_gain;    // limiter: current gain (<= 1)
  float delay[SDSP_LOOKAHEAD];
  float peakwin[SDSP_LOOKAHEAD];
  int pos;
} sdsp_state;

void sdsp_init(sdsp_state *s, int enabled);
// volume 0..100 %: 0 = silent, else -30..0 dB (a step of 5 % = 1.5 dB). The old firmware multiplied linearly.
void sdsp_set_volume(sdsp_state *s, int percent);
void sdsp_reset(sdsp_state *s);  // new utterance: filters and detectors from silence
// in place, any length; with the processing off only the volume is applied (old behaviour, but in dB)
void sdsp_process(sdsp_state *s, int16_t *pcm, int n);

#ifdef __cplusplus
}
#endif
