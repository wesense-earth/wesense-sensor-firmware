#!/bin/bash
# Host test for sht4x_variant.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sht4x_variant.h"
int main() {
    assert(strcmp(sht4xVariantFromSerial(0x151D), "SHT41") == 0);
    assert(strcmp(sht4xVariantFromSerial(0x14C6), "SHT45") == 0);
    assert(strcmp(sht4xVariantFromSerial(0x0D00), "SHT40") == 0);
    assert(strcmp(sht4xVariantFromSerial(0x0FFF), "SHT40") == 0);
    assert(sht4xVariantFromSerial(0x1000) == nullptr);   // unseen serial: unknown, not a guess
    assert(sht4xVariantFromSerial(0x1800) == nullptr);
    assert(sht4xVariantFromSerial(0x0000) == nullptr);
    // what `set_model` accepts: a model, or "detect" to read the serial again
    assert(strcmp(sht4xModelSetting("SHT45"), "SHT45") == 0);
    assert(strcmp(sht4xModelSetting("sht40"), "SHT40") == 0);
    assert(strcmp(sht4xModelSetting("detect"), "") == 0);
    assert(sht4xModelSetting("SHT31") == nullptr);
    assert(sht4xModelSetting("") == nullptr);
    puts("PASS  sht4x variant");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
