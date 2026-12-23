#!/bin/bash
# Host test for median_read.h and sensor_health.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include "median_read.h"
#include "sensor_health.h"

static float script[8][2]; static int pos, fail_at;
static bool sample(float* v) {
  int i = pos++;
  if (i == fail_at) return false;
  v[0] = script[i][0]; v[1] = script[i][1];
  return true;
}
static const float ANY[2] = {INFINITY, INFINITY};
static void run(float a, float b, float c, int failing = -1) {
  float s[3][2] = {{a, a * 10}, {b, b * 10}, {c, c * 10}};
  for (int i = 0; i < 3; i++) { script[i][0] = s[i][0]; script[i][1] = s[i][1]; }
  pos = 0; fail_at = failing;
}
int main() {
  float out[2];
  const float LIMIT[2] = {SPREAD_PRESSURE_HPA, INFINITY};
  run(1005.0f, 1005.9f, 1005.3f); assert(readMedian(sample, LIMIT, out) && out[0] == 1005.3f);  // agreeing: middle one
  run(1005, 1024, 1005); assert(!readMedian(sample, LIMIT, out));      // one bad read, in the middle
  run(1024, 1005, 1005); assert(!readMedian(sample, LIMIT, out));      // first
  run(1005, 1005, 1024); assert(!readMedian(sample, LIMIT, out));      // last
  run(1024, 1024, 1005); assert(!readMedian(sample, LIMIT, out));      // two bad reads cannot outvote the good one
  run(1005, NAN, 1005);  assert(!readMedian(sample, LIMIT, out));
  run(1, 2, 3);          assert(readMedian(sample, ANY, out) && out[0] == 2 && out[1] == 20);
  run(1, 2, 3, 1);       assert(!readMedian(sample, ANY, out));        // one failed read fails the cycle

  SensorHealth h;
  for (int i = 0; i < MAX_START_ATTEMPTS - 1; i++) { startFailed(h); assert(!h.gaveUp); }
  startFailed(h); assert(h.gaveUp);                                                               // gives up after 5 failed starts
  SensorHealth g; startFailed(g); startFailed(g); startSucceeded(g); assert(g.failedStarts == 0); // success resets
  SensorHealth r;
  assert(!readFailed(r)); assert(!readFailed(r)); readSucceeded(r); assert(r.failedReads == 0);   // 2 misses then a hit: still fine
  for (int i = 0; i < MAX_DROPOUTS; i++) {                                                         // keeps disconnecting
    assert(!r.gaveUp);
    for (int k = 0; k < MAX_READ_FAILURES - 1; k++) assert(!readFailed(r));
    assert(readFailed(r));
    startSucceeded(r);                                                                             // restarts fine each time...
  }
  assert(r.gaveUp);                                                                               // ...but the dropouts add up
  puts("PASS  median read and sensor health");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
