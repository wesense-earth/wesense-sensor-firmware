// Reads a one-shot sensor three times in quick succession and returns the median of each value,
// so a single corrupted reading cannot get through.
#pragma once

#define MEDIAN_SAMPLES 3
#define MEDIAN_MAX_VALUES 4

inline float median3(float a, float b, float c) {
  float lo = a < b ? a : b, hi = a < b ? b : a;
  return c < lo ? lo : (c > hi ? hi : c);
}

// sample() fills v[0..values) and returns true on success. Returns false unless all 3 samples succeed
// (shortcut: a sensor that fails one read in three loses that cycle; relax if that proves too strict).
inline bool readMedian(bool (*sample)(float* v), int values, float* out) {
  float s[MEDIAN_SAMPLES][MEDIAN_MAX_VALUES];
  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    if (!sample(s[i])) return false;
  }
  for (int j = 0; j < values; j++) out[j] = median3(s[0][j], s[1][j], s[2][j]);
  return true;
}
