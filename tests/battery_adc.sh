#!/bin/bash
# Host test for battery_adc.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "battery_adc.h"
int main() {
    // An update needs a charged cell, or no cell at all: a board cannot be running from one under 2 V.
    assert(batteryAllowsUpdate(0) && batteryAllowsUpdate(1.9f) && batteryAllowsUpdate(3.8f));
    assert(!batteryAllowsUpdate(2.5f) && !batteryAllowsUpdate(3.6f));
    // The power command.
    assert(!strcmp(powerSetting("battery"), "1") && !strcmp(powerSetting("mains"), "0"));
    assert(!powerSetting("") && !powerSetting("1") && !powerSetting("Battery "));

    assert(batteryPercentFromVolts(3.82f, false) == 50);
    assert(fabsf(batteryPercentFromVolts(4.13f, false) - 95) < 0.1f);
    assert(batteryPercentFromVolts(3.40f, true) == 0);
    assert(batteryPercentFromVolts(3.89f, true) == 50);
    assert(fabsf(batteryPercentFromVolts(4.09f, true) - 90) < 0.1f);
    assert(batteryPercentFromVolts(4.15f, true) == 100);
    for (bool solar : {false, true}) {
        assert(batteryPercentFromVolts(2.5f, solar) == 0);
        assert(batteryPercentFromVolts(4.35f, solar) == 100);
        for (int mv = 3000; mv < 4300; mv++)
            assert(batteryPercentFromVolts((mv + 1) / 1000.0f, solar) >= batteryPercentFromVolts(mv / 1000.0f, solar));
    }
    assert(!batteryMustWait(0.3f, false));   // no cell on the pin
    assert(batteryMustWait(2.8f, false));
    assert(batteryMustWait(3.39f, false));
    assert(!batteryMustWait(3.40f, false));
    assert(batteryMustWait(3.59f, true));    // recovering: wait for more than it stopped at
    assert(!batteryMustWait(3.60f, true));
    puts("PASS  battery percent");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
