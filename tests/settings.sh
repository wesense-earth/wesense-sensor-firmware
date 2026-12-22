#!/bin/bash
# Host test for src/settings.h. Needs g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <string>
#include "settings.h"
static std::string said, saved;
static char name[8], pass[8]; static bool flag; static int num = 1; static float lat; static uint8_t eui[2];
static const Setting T[] = {
  {"name", SET_NAME, name, sizeof(name), 0, 0}, {"pass", SET_SECRET, pass, sizeof(pass), 0, 0},
  {"flag", SET_BOOL, &flag, 1, 0, 0}, {"num", SET_INT, &num, 4, 1, 3},
  {"lat", SET_FLOAT, &lat, 4, -90, 90}, {"eui", SET_HEX, eui, 2, 0, 0}};
static const SettingsStore S = {
  [](const char* k, const char* v) { saved = std::string(k) + "=" + v; return true; },
  []() {}, []() {}, [](const char* l) { said += l; said += "\n"; }};
static std::string run(const char* cmd) { said = saved = ""; settingsCommand(cmd, T, 6, S); return said; }
int main() {
  assert(run("wesense set name=office") == "cfg ok\n" && saved == "name=office" && !strcmp(name, "office"));
  assert(run("wesense set name=a/b").find("cfg error") == 0 && saved.empty() && !strcmp(name, "office"));
  assert(run("wesense set name=toolongname").find("too long") != std::string::npos);
  assert(run("wesense set pass=s3c\"/#") == "cfg ok\n");                // passwords may hold anything printable
  assert(run("wesense set num=4").find("out of range") != std::string::npos && num == 1);
  assert(run("wesense set num=2.5").find("whole") != std::string::npos);
  assert(run("wesense set num=3") == "cfg ok\n" && num == 3);
  assert(run("wesense set lat=-36.85") == "cfg ok\n" && lat < -36.8f);
  assert(run("wesense set lat=nan").find("cfg error") == 0);
  assert(run("wesense set flag=1") == "cfg ok\n" && flag);
  assert(run("wesense set flag=yes").find("cfg error") == 0);
  assert(run("wesense set eui=a1ff") == "cfg ok\n" && eui[0] == 0xa1 && eui[1] == 0xff);
  assert(run("wesense set eui=a1").find("cfg error") == 0);
  assert(run("wesense set eui=zzzz").find("cfg error") == 0);
  assert(run("wesense set nope=1") == "cfg error unknown setting\n");
  assert(run("wesense set nam=1") == "cfg error unknown setting\n");     // no prefix matching
  std::string all = run("wesense get");
  assert(all.find("cfg name=office\n") != std::string::npos);
  assert(all.find("cfg pass=*\n") != std::string::npos && all.find("s3c") == std::string::npos);
  assert(all.find("cfg eui=*\n") != std::string::npos);
  assert(run("hello") == "");                                           // unrelated serial traffic
  puts("PASS  settings parsing and serial commands");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
# Flash store keys are limited to 15 characters.
! grep -oE 'S_[A-Z]+\("[^"]{16,}"' src/config.h
