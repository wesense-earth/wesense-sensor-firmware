#!/bin/bash
# Host test for low_power.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include "low_power.h"
int main() {
  assert(!wifiSleepDue(false, 599999, 300000));  // after a reset: stays awake, even once it has sent
  assert(wifiSleepDue(false, 600000, 0));        // then sleeps, even with no network
  assert(!wifiSleepDue(true, 8000, 0));          // woken, not yet sent
  assert(wifiSleepDue(true, 30000, 0));          // gives up
  assert(!wifiSleepDue(true, 9000, 8000));       // just sent
  assert(wifiSleepDue(true, 10000, 8000));
  assert(wifiSleepMs(300000, 8000) == 292000);
  assert(wifiSleepMs(300000, 400000) == 1000);
  puts("low_power: ok");
}
CPP
"$CXX" -std=c++17 -Wall -Wextra -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
