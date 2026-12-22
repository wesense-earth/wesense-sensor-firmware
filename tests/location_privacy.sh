#!/bin/bash
# Host test for location_privacy.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include "location_privacy.h"
int main() {
    assert(locationE5(-36.848461, GPS_PRIVACY_OFF) == -3684846);
    assert(locationE5(-36.848461, GPS_PRIVACY_OBFUSCATED) == -3684800);
    assert(locationE5(174.763336, GPS_PRIVACY_OBFUSCATED) == 17476300);
    assert(locationE5(-36.848561, GPS_PRIVACY_OBFUSCATED) == -3684900);
    assert(locationE5(-36.848461, GPS_PRIVACY_REDUCED) == -3685000);
    assert(locationE5(0.0, GPS_PRIVACY_OBFUSCATED) == 0);
    puts("PASS  location privacy");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
