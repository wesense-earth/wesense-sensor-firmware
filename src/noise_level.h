// A-weighted sound level from microphone samples. Only the level leaves the board, never audio.
#pragma once
#include <math.h>
#include <stdint.h>

#define NOISE_SAMPLE_RATE 48000

// IM73D122: -26 dBFS (full scale sine) at 94 dB SPL.
const float NOISE_DBFS_TO_SPL = 120.0f;
// The IM73D122 has 73 dB(A) SNR, so its own noise is about 21 dB(A): nothing real reads below this.
const float NOISE_FLOOR_DB = 15.0f;

// The A-weighting curve (IEC 61672) as six first-order filters, by the bilinear transform.
// shortcut: reads low above about 6 kHz at this sample rate; correct that if class 2 accuracy is wanted.
struct AWeighting {
  float x1[6] = {0}, y1[6] = {0};
  float step(float x) {
    static const float POLE_HZ[6] = {20.598997f, 20.598997f, 107.65265f, 737.86223f, 12194.217f, 12194.217f};
    for (int i = 0; i < 6; i++) {
      float w = 2.0f * (float)M_PI * POLE_HZ[i], c = 2.0f * NOISE_SAMPLE_RATE;
      bool highpass = i < 4;
      float b0 = (highpass ? c : w) / (c + w), b1 = highpass ? -b0 : b0;
      float y = b0 * x + b1 * x1[i] - (w - c) / (c + w) * y1[i];
      x1[i] = x;
      y1[i] = y;
      x = y;
    }
    return x * 1.2589f;  // 0 dB at 1 kHz
  }
};

struct NoiseMeter {
  AWeighting filter;
  double sum = 0;
  uint32_t count = 0;
  // settle: run the filter without counting, while the microphone and filter start up
  void add(int16_t sample, bool settle) {
    float y = filter.step(sample / 32768.0f);
    if (!settle) { sum += (double)y * y; count++; }
  }
  // dB(A) SPL, or NAN when it is quieter than the microphone itself can be: nothing is connected
  float decibels() const {
    if (!count) return NAN;
    float db = 10.0f * log10f((float)(2.0 * sum / count)) + NOISE_DBFS_TO_SPL;
    return db >= NOISE_FLOOR_DB ? db : NAN;
  }
};
