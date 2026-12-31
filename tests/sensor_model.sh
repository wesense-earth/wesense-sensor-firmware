#!/bin/sh
# The sensor model a reading is sent with: the SHT4x variant goes with it when it is known.
set -eu
cd "$(dirname "$0")/.."
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
{
    cat <<'CPP'
#include <assert.h>
#include <ctype.h>
#include <stdio.h>
#include <string>
struct String {
    std::string s;
    String(const char* c) : s(c) {}
    void toLowerCase() { for (char& c : s) c = tolower(c); }
    int indexOf(const char* f) const { size_t at = s.find(f); return at == std::string::npos ? -1 : (int)at; }
};
CPP
    sed -n '/^typedef enum _wesense_homebrew_v2_SensorModel/,/} wesense_homebrew_v2_SensorModel;/p' src/wesense_homebrew_v2.pb.h
    sed -n '/^wesense_homebrew_v2_SensorModel mapSensorModelV2/,/^}/p' src/protobuf_encoder_v2.h
    cat <<'CPP'
int main() {
    assert(mapSensorModelV2("SHT40") == wesense_homebrew_v2_SensorModel_SHT40);
    assert(mapSensorModelV2("SHT41") == wesense_homebrew_v2_SensorModel_SHT41);
    assert(mapSensorModelV2("SHT45") == wesense_homebrew_v2_SensorModel_SHT45);
    assert(mapSensorModelV2("SHT4x") == wesense_homebrew_v2_SensorModel_SHT4X);
    assert(mapSensorModelV2("AHT20") == wesense_homebrew_v2_SensorModel_AHT20);
    assert(mapSensorModelV2("BMP58x") == wesense_homebrew_v2_SensorModel_BMP5XX);
    assert(mapSensorModelV2("BMP580") == wesense_homebrew_v2_SensorModel_BMP580);
    assert(mapSensorModelV2("BMP581") == wesense_homebrew_v2_SensorModel_BMP581);
    assert(mapSensorModelV2("BMP585") == wesense_homebrew_v2_SensorModel_BMP585);
    assert(mapSensorModelV2("INA219") == wesense_homebrew_v2_SensorModel_INA219);
    assert(mapSensorModelV2("INA226") == wesense_homebrew_v2_SensorModel_INA226);
    assert(mapSensorModelV2("TSL2591") == wesense_homebrew_v2_SensorModel_TSL2591);
    assert(mapSensorModelV2("LTR-390UV") == wesense_homebrew_v2_SensorModel_LTR390);
    assert(mapSensorModelV2("SPS30") == wesense_homebrew_v2_SensorModel_SPS30);
    assert(mapSensorModelV2("IM73D122") == wesense_homebrew_v2_SensorModel_IM73D122);
    puts("PASS  sensor model");
}
CPP
} > "$dir/t.cpp"
${CXX:-g++} -std=c++17 "$dir/t.cpp" -o "$dir/t"
"$dir/t"
