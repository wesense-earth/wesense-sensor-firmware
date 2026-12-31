#!/bin/sh
# The sound level: A-weighting at known frequencies, and the microphone's sensitivity.
set -eu
cd "$(dirname "$0")/.."
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include "noise_level.h"
// Level of a sine at the microphone's 94 dB SPL reference (-26 dBFS)
static float level(float hz) {
  NoiseMeter m;
  double amplitude = pow(10, -26 / 20.0) * 32768;
  for (int i = 0; i < NOISE_SAMPLE_RATE; i++)
    m.add((int16_t)lround(amplitude * sin(2 * M_PI * hz * i / NOISE_SAMPLE_RATE)), i < NOISE_SAMPLE_RATE / 5);
  return m.decibels();
}
int main() {
  assert(fabsf(level(1000) - 94.0f) < 0.2f);
  assert(fabsf(level(100) - (94.0f - 19.1f)) < 0.3f);
  assert(fabsf(level(4000) - (94.0f + 1.0f)) < 0.8f);
  NoiseMeter silent;
  for (int i = 0; i < 100; i++) silent.add(0, false);
  assert(isnan(silent.decibels()));
  NoiseMeter stuck;  // a data pin held high
  for (int i = 0; i < NOISE_SAMPLE_RATE; i++) stuck.add(32767, i < NOISE_SAMPLE_RATE / 5);
  assert(isnan(stuck.decibels()));
  puts("PASS  noise level");
}
CPP
${CXX:-g++} -std=c++17 -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
