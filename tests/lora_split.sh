#!/bin/bash
# Host test for src/lora_split.h. Needs gcc and g++; no Arduino or board.
set -eu
cd "$(dirname "$0")/.."
CC=${CC:-gcc}
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <pb_decode.h>
#include "lora_split.h"

typedef wesense_homebrew_v2_SensorReadingV2 Reading;
typedef wesense_homebrew_v2_DeviceMetadataV2 Details;

static Reading reading(int n) {
  Reading r = wesense_homebrew_v2_SensorReadingV2_init_zero;
  r.device_id = 0xfce8c0741230ULL; r.timestamp = 1798325000u; r.measurements_count = n;
  for (int i = 0; i < n; i++) {
    r.measurements[i].reading_type = (wesense_homebrew_v2_ReadingType)(i + 1);
    r.measurements[i].value = 100.5f + i;
    r.measurements[i].sensor_model = (wesense_homebrew_v2_SensorModel)_wesense_homebrew_v2_SensorModel_MAX;
  }
  return r;
}

static void splits(int n, size_t max) {
  Reading full = reading(n);
  size_t next = 0, len; uint8_t buf[255]; int seen = 0;
  while ((len = loraReadingPacket(full, &next, buf, max)) > 0) {
    assert(len <= max);
    Reading got = wesense_homebrew_v2_SensorReadingV2_init_zero;
    pb_istream_t in = pb_istream_from_buffer(buf, len);
    assert(pb_decode(&in, wesense_homebrew_v2_SensorReadingV2_fields, &got));
    assert(got.device_id == full.device_id && got.timestamp == full.timestamp);
    for (int i = 0; i < got.measurements_count; i++, seen++)
      assert(got.measurements[i].reading_type == full.measurements[seen].reading_type &&
             got.measurements[i].value == full.measurements[seen].value);
  }
  assert(seen == n && next == (size_t)n);
}

static Details details() {
  Details d = wesense_homebrew_v2_DeviceMetadataV2_init_zero;
  d.device_id = 0xfce8c0741230ULL; d.timestamp = 1798325000u;
  d.latitude_e5 = -3685687; d.longitude_e5 = 17475770; d.altitude_cm = 6700;
  d.board_type = (wesense_homebrew_v2_BoardType)1; d.deployment_type = (wesense_homebrew_v2_DeploymentType)1;
  memset(d.node_name, 'n', 24);
  strcpy(d.firmware_version, "v1.0.0-alpha.7");
  memset(d.node_info, 'i', 64);
  memset(d.node_info_url, 'u', 96);
  return d;
}

struct Got { int packets, located, name, version, info, url; };
static uint8_t lastDropped;
static Got collect(size_t max) {
  Details full = details();
  uint8_t pending = LORA_DETAILS_ALL, buf[255]; lastDropped = 0; size_t len; Got g = {0, 0, 0, 0, 0, 0};
  while ((len = loraDetailsPacket(full, &pending, buf, max, &lastDropped)) > 0) {
    assert(len <= max && ++g.packets < 10);
    Details d = wesense_homebrew_v2_DeviceMetadataV2_init_zero;
    pb_istream_t in = pb_istream_from_buffer(buf, len);
    assert(pb_decode(&in, wesense_homebrew_v2_DeviceMetadataV2_fields, &d));
    assert(d.device_id == full.device_id && d.timestamp == full.timestamp);
    if (d.latitude_e5) { assert(d.latitude_e5 == full.latitude_e5 && d.deployment_type == full.deployment_type); g.located++; }
    g.name += !!d.node_name[0]; g.version += !!d.firmware_version[0];
    g.info += !!d.node_info[0]; g.url += !!d.node_info_url[0];
  }
  assert(pending == 0);
  return g;
}

int main() {
  for (size_t max = LORA_MIN_PAYLOAD; max <= 222; max++) { splits(14, max); splits(1, max); }

  uint8_t buf[255]; size_t next = 0;
  Reading full = reading(14);
  assert(loraReadingPacket(full, &next, buf, 20) == 0 && next == 0);
  Reading none = reading(0);
  assert(loraReadingPacket(none, &next, buf, 222) == 0);

  Got slow = collect(53);
  assert(slow.located >= 1 && slow.name == 1 && slow.version == 1 && slow.info == 0 && slow.url == 0);
  assert(lastDropped == (8 | 16));   // the information and the link, to say so in the log
  Got fast = collect(222);
  assert(fast.packets == 2 && fast.located == 2 && fast.name == 1 && fast.info == 1 && fast.url == 1);
  uint8_t pending = LORA_DETAILS_ALL;
  assert(loraDetailsPacket(details(), &pending, buf, 20) == 0 && pending == LORA_DETAILS_ALL);

  assert(!loraSfAllowed("US915", 10) && !loraSfAllowed("AU915", 6) && !loraSfAllowed("AU915", 13));
  assert(loraSfAllowed("US915", 0) && loraSfAllowed("US915", 9) && loraSfAllowed("AU915", 12));
  assert(loraDrForSf("AU915", 9) == 3 && loraDrForSf("US915", 7) == 3 && loraDrForSf("EU868", 12) == 0);
  assert(loraSfForDr("US915", 3) == 7 && loraSfForDr("AU915", 5) == 7);
  // The fast rates above those are wider, not a lower spreading factor.
  assert(loraSfForDr("US915", 4) == 8 && loraSfForDr("AU915", 6) == 8 && loraSfForDr("EU868", 6) == 7);
  // Automatic joining goes one step slower after each failure, as far as a join fits, then starts over.
  { int eu[] = {9, 10, 11, 12, 9}, au[] = {9, 10, 9, 10, 9};
    for (int i = 0; i < 5; i++)
      assert(loraJoinSf("EU868", i) == eu[i] && loraJoinSf("AU915", i) == au[i] &&
             loraJoinSf("US915", i) == au[i] && loraJoinSf("AS923", i) == au[i]); }

  // RadioLib's figure wraps round when nothing fits (SF11 on AU915 with the 0.4 s limit: 243 of 51).
  assert(loraRoomFor(243, 51) == 0 && loraRoomFor(252, 51) == 0 && loraRoomFor(51, 51) == 51 && loraRoomFor(11, 51) == 11);

  // Join counters as RadioLib 7 saved them (14 bytes, low byte first): 0x0102 joins sent, 0x030405 accepted.
  const uint8_t old[14] = {4, 0, 0, 0, 1, 0, 0, 0x02, 0x01, 0x05, 0x04, 0x03, 0, 0};
  uint16_t dev = 0;
  uint32_t join = 0;
  loraOldJoinCounters(old, &dev, &join);
  assert(dev == 0x0102 && join == 0x030405);
  // A fixed speed is used to join too, but no join request may be longer than the region allows.
  assert(loraJoinSfFixed("AU915", 12) == 10 && loraJoinSfFixed("AS923", 11) == 10 && loraJoinSfFixed("AU915", 7) == 7);
  assert(loraJoinSfFixed("EU868", 12) == 12 && loraJoinSfFixed("US915", 9) == 9);
  // RadioLib answers above zero when a reply came in, and below zero for two kinds of success.
  assert(!loraIsError(0) && !loraIsError(1) && !loraIsError(2) && !loraIsError(-1117) && !loraIsError(-1118));
  assert(loraIsError(-1101) && loraIsError(-1114));
  puts("PASS  LoRaWAN splitting and speeds");
}
CPP
for f in pb_common pb_encode pb_decode wesense_homebrew_v2.pb; do $CC -Isrc -c "src/$f.c" -o "$dir/$f.o"; done
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" "$dir"/*.o -o "$dir/t"
"$dir/t"
