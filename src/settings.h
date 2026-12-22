// Settings kept on the board (flash), entered over USB serial. Firmware images hold no settings
// and no secrets, and updating the firmware leaves them in place.
// Plain C++ so tests/settings.sh can run it on a computer; storage is supplied by the caller.
//
// Serial protocol, one command per line; every reply ends with "cfg ok" or "cfg error <why>":
//   wesense get              list settings (passwords show as * when set)
//   wesense set key=value    change one
//   wesense erase            forget all of them
//   wesense reboot           restart so that changes take effect
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum SettingType { SET_TEXT, SET_NAME, SET_CODE, SET_SECRET, SET_BOOL, SET_INT, SET_FLOAT, SET_HEX };

struct Setting {
  const char* key;    // at most 15 characters, the flash store's limit
  SettingType type;
  void* value;
  size_t size;        // bytes at value
  long low, high;     // limits for SET_INT and SET_FLOAT
};

// Parses text into the setting. Returns NULL, or why the text is not acceptable (value untouched).
inline const char* settingParse(const Setting& s, const char* text) {
  size_t n = strlen(text);
  for (size_t i = 0; i < n; i++)
    if ((unsigned char)text[i] < 32) return "control characters are not allowed";
  switch (s.type) {
    case SET_NAME:   // ends up inside MQTT topics
      if (strpbrk(text, "/+#\"\\")) return "cannot contain / + # quotes or backslashes";
      break;
    case SET_CODE:   // ISO 3166, also part of the topic
      for (size_t i = 0; i < n; i++)
        if (!((text[i] >= 'a' && text[i] <= 'z') || (text[i] >= '0' && text[i] <= '9')))
          return "use lowercase letters and digits";
      break;
    case SET_TEXT:
      if (strpbrk(text, "\"\\")) return "cannot contain quotes or backslashes";
      break;
    case SET_BOOL:
      if (strcmp(text, "0") && strcmp(text, "1")) return "use 0 or 1";
      *(bool*)s.value = text[0] == '1';
      return NULL;
    case SET_INT: case SET_FLOAT: {
      char* end;
      double v = strtod(text, &end);
      if (!n || *end || !(v >= s.low && v <= s.high)) return "number out of range";
      if (s.type == SET_INT) {
        if (v != (long)v) return "whole number needed";
        *(int*)s.value = (int)v;
      } else {
        *(float*)s.value = (float)v;
      }
      return NULL;
    }
    case SET_HEX: {  // exactly size bytes; empty clears
      uint8_t* out = (uint8_t*)s.value;
      if (n != 0 && n != s.size * 2) return "wrong number of hex digits";
      for (size_t i = 0; i < n; i++)
        if (!strchr("0123456789abcdefABCDEF", text[i])) return "not hex";
      memset(out, 0, s.size);
      for (size_t i = 0; i < n / 2; i++) {
        char byte[3] = {text[2 * i], text[2 * i + 1], 0};
        out[i] = (uint8_t)strtoul(byte, NULL, 16);
      }
      return NULL;
    }
    case SET_SECRET:
      break;
  }
  if (n >= s.size) return "too long";
  memcpy(s.value, text, n + 1);
  return NULL;
}

// What "get" shows. Secrets are never read back.
inline void settingShow(const Setting& s, char* out, size_t outSize) {
  out[0] = 0;
  switch (s.type) {
    case SET_BOOL:  snprintf(out, outSize, "%d", *(bool*)s.value ? 1 : 0); break;
    case SET_INT:   snprintf(out, outSize, "%d", *(int*)s.value); break;
    case SET_FLOAT: snprintf(out, outSize, "%.6f", (double)*(float*)s.value); break;
    case SET_SECRET: snprintf(out, outSize, "%s", *(char*)s.value ? "*" : ""); break;
    case SET_HEX: {
      const uint8_t* b = (const uint8_t*)s.value;
      bool set = false;
      for (size_t i = 0; i < s.size; i++) set = set || b[i];
      if (set) snprintf(out, outSize, "*");
      break;
    }
    default: snprintf(out, outSize, "%s", (const char*)s.value);
  }
}

struct SettingsStore {
  bool (*save)(const char* key, const char* text);
  void (*erase)();
  void (*reboot)();
  void (*say)(const char* line);
};

inline void settingsCommand(const char* line, const Setting* table, size_t count, const SettingsStore& store) {
  if (strncmp(line, "wesense ", 8) != 0) return;   // other serial traffic
  const char* cmd = line + 8;
  char reply[200];
  if (!strcmp(cmd, "get")) {
    for (size_t i = 0; i < count; i++) {
      char value[140];
      settingShow(table[i], value, sizeof(value));
      snprintf(reply, sizeof(reply), "cfg %s=%s", table[i].key, value);
      store.say(reply);
    }
    store.say("cfg ok");
  } else if (!strncmp(cmd, "set ", 4)) {
    const char* key = cmd + 4;
    const char* eq = strchr(key, '=');
    for (size_t i = 0; eq && i < count; i++) {
      if (strlen(table[i].key) != (size_t)(eq - key) || strncmp(table[i].key, key, eq - key)) continue;
      const char* why = settingParse(table[i], eq + 1);
      if (!why && !store.save(table[i].key, eq + 1)) why = "could not write to flash";
      if (why) {
        snprintf(reply, sizeof(reply), "cfg error %s: %s", table[i].key, why);
        store.say(reply);
      } else {
        store.say("cfg ok");
      }
      return;
    }
    store.say("cfg error unknown setting");
  } else if (!strcmp(cmd, "erase")) {
    store.erase();
    store.say("cfg ok");
  } else if (!strcmp(cmd, "reboot")) {
    store.say("cfg ok");
    store.reboot();
  } else {
    store.say("cfg error unknown command");
  }
}
