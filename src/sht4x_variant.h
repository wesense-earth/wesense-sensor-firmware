// SHT4x model from the upper 16 bits of its serial number.
// Sensirion documents no such pattern: each entry is from a part of known model (see SHT4X_SERIALS.md).
#pragma once
#include <stdint.h>

// Returns "SHT40", "SHT41" or "SHT45", or nullptr when the serial is not one we have seen.
inline const char* sht4xVariantFromSerial(uint16_t upperWord) {
  if (upperWord == 0x151D) return "SHT41";
  if (upperWord == 0x14C6) return "SHT45";
  if (upperWord >= 0x0D00 && upperWord <= 0x0FFF) return "SHT40";
  return nullptr;
}
