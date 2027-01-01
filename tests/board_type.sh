#!/bin/sh
# What a board says it is. The WeSense solar node is built as a plain C6, so its setting decides.
set -eu
cd "$(dirname "$0")/.."
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
{
    echo '#include <assert.h>'
    echo '#include <stdio.h>'
    sed -n '/^typedef enum _wesense_homebrew_v2_BoardType/,/} wesense_homebrew_v2_BoardType;/p' src/wesense_homebrew_v2.pb.h
    echo 'static bool BOARD_IS_SOLAR_NODE = false;'
    sed -n '/^enum BoardType/,/^};/p' src/board_config.h
    sed -n '/^wesense_homebrew_v2_BoardType mapBoardTypeV2/,/^}/p' src/protobuf_encoder_v2.h
    cat <<'CPP'
int main() {
    assert(mapBoardTypeV2(BOARD_ESP32_C6_GENERIC) == wesense_homebrew_v2_BoardType_ESP32_C6_DEVKIT);
    BOARD_IS_SOLAR_NODE = true;
    assert(mapBoardTypeV2(BOARD_ESP32_C6_GENERIC) == wesense_homebrew_v2_BoardType_WESENSE_SOLAR_NODE);
    // The setting says nothing about other boards.
    assert(mapBoardTypeV2(BOARD_ESP32_C6_BEETLE) == wesense_homebrew_v2_BoardType_DFROBOT_ESP32_C6_BEETLE);
    assert(mapBoardTypeV2(BOARD_ESP32_GENERIC) == wesense_homebrew_v2_BoardType_ESP32_DEVKIT);
    assert(mapBoardTypeV2(BOARD_RAK3312) == wesense_homebrew_v2_BoardType_RAK3312);
    assert(mapBoardTypeV2(BOARD_ESP32_C5_GENERIC) == wesense_homebrew_v2_BoardType_ESP32_C5_DEVKIT);
    puts("PASS  board type");
}
CPP
} > "$dir/t.cpp"
${CXX:-g++} -std=c++17 "$dir/t.cpp" -o "$dir/t"
"$dir/t"
