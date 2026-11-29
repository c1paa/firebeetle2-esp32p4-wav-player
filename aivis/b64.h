// Base64 decoding for the command lines of the host ("pcm", "ota data", "c6ota data"). Plain C: the same file is
// built for the P4 and, in the tests of aivis-capturesys (tests/test_firmware_c.py), on the Mac.
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Decodes `in` (up to '\0' or '='; spaces and '\r' skipped) into out[0..cap). Returns the byte count, or -1 on a
// character outside the alphabet or when out is too small.
int b64_decode(const char *in, uint8_t *out, size_t cap);

#ifdef __cplusplus
}
#endif
