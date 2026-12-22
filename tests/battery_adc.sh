#!/bin/bash
# Host test for battery_adc.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "battery_adc.h"
int main() {
    assert(batteryPercentFromVolts(2.5f) == 0);
    assert(batteryPercentFromVolts(3.30f) == 0);
    assert(batteryPercentFromVolts(3.82f) == 50);
    assert(fabsf(batteryPercentFromVolts(4.13f) - 95) < 0.1f);
    assert(batteryPercentFromVolts(4.20f) == 100);
    assert(batteryPercentFromVolts(4.35f) == 100);
    for (int mv = 3000; mv < 4300; mv++)
        assert(batteryPercentFromVolts((mv + 1) / 1000.0f) >= batteryPercentFromVolts(mv / 1000.0f));
    puts("PASS  battery percent");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
