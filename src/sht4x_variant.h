// SHT4x model from the upper 16 bits of its serial number.
// Sensirion documents no such pattern: each entry is from a part of known model (see SHT4X_SERIALS.md).
#pragma once
#include <stdint.h>
#include <strings.h>

// Returns "SHT40", "SHT41" or "SHT45", or nullptr when the serial is not one we have seen.
inline const char* sht4xVariantFromSerial(uint16_t upperWord) {
  if (upperWord == 0x151D) return "SHT41";
  if (upperWord == 0x14C6) return "SHT45";
  if (upperWord >= 0x0D00 && upperWord <= 0x0FFF) return "SHT40";
  return nullptr;
}

// The sht4x_model setting for what was asked: a model, "" for "detect", nullptr for anything else.
inline const char* sht4xModelSetting(const char* asked) {
  static const char* const models[] = {"SHT40", "SHT41", "SHT45"};
  for (const char* model : models)
    if (strcasecmp(asked, model) == 0) return model;
  return strcasecmp(asked, "detect") == 0 ? "" : nullptr;
}
