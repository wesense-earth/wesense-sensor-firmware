// LoRaWAN speeds, and cutting messages into packets that fit them.
// A slower speed reaches further but carries less, so one set may take several packets.
// Every packet is a complete message with the device and time, so nothing is reassembled.
#pragma once
#include <string.h>
#include <pb_encode.h>
#include "wesense_homebrew_v2.pb.h"

// A packet with the device, the time and one measurement, in its largest encoding.
const size_t LORA_MIN_PAYLOAD = 27;

// 0 is automatic. SF10 to SF12 do not exist or carry nothing in the US band.
inline bool loraSfAllowed(const char* region, int sf) {
  return sf == 0 || (sf >= 7 && sf <= (strcmp(region, "US915") ? 12 : 9));
}

// The US band numbers its data rates differently from the rest.
inline uint8_t loraDrForSf(const char* region, int sf) { return (strcmp(region, "US915") ? 12 : 10) - sf; }
inline int loraSfForDr(const char* region, int dr) {
  int base = strcmp(region, "US915") ? 12 : 10, sf = base - dr;
  // The rates past SF7 use a wider channel: SF8 at 500 kHz in US915 and AU915, SF7 at 250 kHz elsewhere.
  if (sf >= 7) return sf;
  return (!strcmp(region, "US915") || !strcmp(region, "AU915")) ? 8 : 7;
}

// RadioLib's "room in the next packet" wraps round to a large number when nothing fits, so
// anything over what the speed can carry at all means no room.
inline size_t loraRoomFor(size_t reported, size_t most) { return reported > most ? 0 : reported; }

// The join counters from the 14 bytes RadioLib 7 saved: join requests sent, and the last accept.
inline void loraOldJoinCounters(const uint8_t* saved, uint16_t* sent, uint32_t* accepted) {
  *sent = saved[7] | saved[8] << 8;
  *accepted = saved[9] | saved[10] << 8 | (uint32_t)saved[11] << 16;
}

// The slowest speed a join request may be sent at: longer ones exceed the airtime limit.
inline int loraSlowestJoinSf(const char* region) {
  return !strcmp(region, "US915") || !strcmp(region, "AU915") || !strcmp(region, "AS923") ? 10 : 12;
}

inline int loraJoinSfFixed(const char* region, int sf) {
  return sf < loraSlowestJoinSf(region) ? sf : loraSlowestJoinSf(region);
}

// The speed for an automatic join: SF9, one step slower after each failure, then SF9 again so
// an outage does not leave the node slow.
inline int loraJoinSf(const char* region, int failures) {
  return 9 + failures % (loraSlowestJoinSf(region) - 9 + 1);
}

// sendReceive answers 1 or 2 when a reply arrived, and -1117/-1118 for two kinds of success.
inline bool loraIsError(int code) { return code < 0 && code != -1117 && code != -1118; }

inline size_t loraEncode(const pb_msgdesc_t* fields, const void* msg, uint8_t* buf, size_t max) {
  pb_ostream_t out = pb_ostream_from_buffer(buf, max);
  return pb_encode(&out, fields, msg) ? out.bytes_written : 0;
}

inline bool loraFits(const pb_msgdesc_t* fields, const void* msg, size_t max) {
  size_t size = 0;
  return pb_get_encoded_size(&size, fields, msg) && size <= max;
}

// As many measurements from *next as fit. 0 when none are left or not even one fits.
inline size_t loraReadingPacket(const wesense_homebrew_v2_SensorReadingV2& full, size_t* next,
                                uint8_t* buf, size_t max) {
  wesense_homebrew_v2_SensorReadingV2 part = full;
  part.measurements_count = 0;
  size_t i = *next;
  while (i < full.measurements_count) {
    part.measurements[part.measurements_count] = full.measurements[i];
    part.measurements_count++;
    if (!loraFits(wesense_homebrew_v2_SensorReadingV2_fields, &part, max)) { part.measurements_count--; break; }
    i++;
  }
  if (!part.measurements_count) return 0;
  size_t len = loraEncode(wesense_homebrew_v2_SensorReadingV2_fields, &part, buf, max);
  if (len) *next = i;
  return len;
}

// Device details still to send: bit 0 the location and board, then the four texts.
const uint8_t LORA_DETAILS_ALL = 0x1F;

// One packet of details. Every packet carries the location and board, except one for a text
// too long to travel with them, which carries only the device and time. A text too long even
// then is dropped from *pending. 0 when nothing is left or the location does not fit.
inline size_t loraDetailsPacket(const wesense_homebrew_v2_DeviceMetadataV2& full, uint8_t* pending,
                                uint8_t* buf, size_t max, uint8_t* dropped = nullptr) {
  const pb_msgdesc_t* fields = wesense_homebrew_v2_DeviceMetadataV2_fields;
  wesense_homebrew_v2_DeviceMetadataV2 core = full;
  core.node_name[0] = core.firmware_version[0] = core.node_info[0] = core.node_info_url[0] = '\0';
  wesense_homebrew_v2_DeviceMetadataV2 bare = wesense_homebrew_v2_DeviceMetadataV2_init_zero;
  bare.device_id = full.device_id;
  bare.timestamp = full.timestamp;
  if (!*pending || !loraFits(fields, &core, max)) return 0;

  struct Text { const char* from; char* core; char* bare; };
  const Text texts[] = {
    {full.node_name, core.node_name, bare.node_name},
    {full.firmware_version, core.firmware_version, bare.firmware_version},
    {full.node_info, core.node_info, bare.node_info},
    {full.node_info_url, core.node_info_url, bare.node_info_url}};

  bool sendCore = *pending & 1, added = false;
  *pending &= ~1;
  for (int i = 0; i < 4; i++) {
    uint8_t bit = 2 << i;
    if (!(*pending & bit)) continue;
    if (!texts[i].from[0]) { *pending &= ~bit; continue; }
    strcpy(texts[i].core, texts[i].from);
    if (loraFits(fields, &core, max)) { *pending &= ~bit; added = true; continue; }
    texts[i].core[0] = '\0';
    strcpy(texts[i].bare, texts[i].from);
    if (!loraFits(fields, &bare, max)) {                  // never fits at this speed
      *pending &= ~bit;
      if (dropped) *dropped |= bit;
    }
    texts[i].bare[0] = '\0';
  }
  if (sendCore || added) return loraEncode(fields, &core, buf, max);

  // Only texts that cannot travel with the location are left: send the first on its own.
  for (int i = 0; i < 4; i++) {
    uint8_t bit = 2 << i;
    if (!(*pending & bit)) continue;
    strcpy(texts[i].bare, texts[i].from);
    *pending &= ~bit;
    return loraEncode(fields, &bare, buf, max);
  }
  return 0;
}
