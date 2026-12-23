// Reads a one-shot sensor three times in quick succession. The three must agree to within the limit for
// each value, otherwise nothing is reported this cycle. The middle reading is the one sent.
#pragma once
#include <math.h>
#ifdef ARDUINO
#include <Arduino.h>
#endif

#define MEDIAN_SAMPLES 3

// How far apart the three readings of each kind of value may be. Real air cannot change this much in
// a fraction of a second, and sensor noise is far smaller, so a wider spread means a corrupted read.
const float SPREAD_TEMPERATURE_C = 1.0f;
const float SPREAD_HUMIDITY_PCT = 3.0f;
const float SPREAD_PRESSURE_HPA = 1.0f;
const float SPREAD_UNCHECKED = INFINITY;  // gas resistance: moves a lot between heater cycles

inline float median3(float a, float b, float c) {
  float lo = a < b ? a : b, hi = a < b ? b : a;
  return c < lo ? lo : (c > hi ? hi : c);
}

// sample() fills v[0..N) and returns true on success. Returns false unless all 3 samples succeed and agree
// (shortcut: a sensor that fails one read in three loses that cycle; relax if that proves too strict).
template <int N>
inline bool readMedian(bool (*sample)(float* v), const float (&maxSpread)[N], float (&out)[N]) {
  float s[MEDIAN_SAMPLES][N];
  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    if (!sample(s[i])) return false;
  }
  for (int j = 0; j < N; j++) {
    float a = s[0][j], b = s[1][j], c = s[2][j], limit = maxSpread[j];
    // Written as "not within" so that a NaN reading also fails
    if (!(fabsf(a - b) <= limit && fabsf(b - c) <= limit && fabsf(a - c) <= limit)) {
#ifdef ARDUINO
      Serial.printf("Readings disagree: %.2f, %.2f, %.2f (limit %.2f)\n", a, b, c, limit);
#endif
      return false;
    }
    out[j] = median3(a, b, c);
  }
  return true;
}
