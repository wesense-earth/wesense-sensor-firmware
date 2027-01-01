// The list published for each board: board|build|size|sha256|file|signature
// The signature (ECDSA P-256, DER, hex) covers everything before the last '|'.
// Plain C++ so tests/ota.sh can run it on a computer.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct OtaManifest {
  char board[16];
  uint32_t build;       // commit time of the release; higher is newer
  uint32_t size;
  uint8_t sha256[32];
  char file[81];        // a plain file name in the same folder
  uint8_t sig[80];
  size_t sigLen;
  size_t signedLen;     // how many bytes of the text the signature covers
};

inline bool otaHex(const char* s, size_t n, uint8_t* out) {
  for (size_t i = 0; i < n; i++) {
    char c = s[i];
    int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
    if (v < 0) return false;
    out[i / 2] = i % 2 ? (out[i / 2] | v) : (v << 4);
  }
  return true;
}

inline bool otaNumber(const char* s, size_t n, uint32_t* out) {
  if (n < 1 || n > 10) return false;
  uint64_t v = 0;
  for (size_t i = 0; i < n; i++) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10 + (s[i] - '0');
  }
  if (v > 0xFFFFFFFFULL) return false;
  *out = (uint32_t)v;
  return true;
}

inline bool otaParseManifest(const char* text, OtaManifest& m) {
  const char* field[6];
  size_t len[6];
  const char* p = text;
  for (int i = 0; i < 6; i++) {
    const char* bar = strchr(p, '|');
    if ((bar == NULL) != (i == 5)) return false;
    field[i] = p;
    len[i] = bar ? (size_t)(bar - p) : strlen(p);
    if (bar) p = bar + 1;
  }
  if (!len[0] || len[0] >= sizeof(m.board) || !len[4] || len[4] >= sizeof(m.file)) return false;
  if (len[3] != 64 || len[5] < 16 || len[5] > 2 * sizeof(m.sig) || len[5] % 2) return false;
  if (!otaNumber(field[1], len[1], &m.build) || !otaNumber(field[2], len[2], &m.size)) return false;
  if (!otaHex(field[3], len[3], m.sha256) || !otaHex(field[5], len[5], m.sig)) return false;
  memcpy(m.board, field[0], len[0]); m.board[len[0]] = 0;
  memcpy(m.file, field[4], len[4]); m.file[len[4]] = 0;
  if (strspn(m.file, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-") != len[4]) return false;
  m.sigLen = len[5] / 2;
  m.signedLen = (size_t)(field[5] - text) - 1;
  return true;
}

// NULL when the (already signature-checked) release may be installed on this board.
inline const char* otaRejectReason(const OtaManifest& m, const char* myBoard, uint32_t myBuild,
                                   uint32_t failedBuild, uint32_t slotSize) {
  if (strcmp(m.board, myBoard) != 0) return "it is for a different board";
  if (m.build <= myBuild) return "already up to date";
  if (m.build == failedBuild) return "that release already failed its trial on this board";
  if (m.size == 0 || m.size > slotSize) return "it does not fit the update slot";
  return NULL;
}

// The "update_mode" setting for a system/update_mode command, or NULL if the payload is not one.
inline const char* updateModeSetting(const char* payload) {
  if (!strcmp(payload, "daily")) return "2";
  if (!strcmp(payload, "manual")) return "1";
  return NULL;
}

// What is known about a trial that did not pass. ending: why the board last restarted, "" if unknown.
inline void otaTrialStory(char* out, size_t size, uint32_t ranSeconds, bool mqttSeen,
                          const char* missing, const char* ending) {
  int n = ranSeconds ? snprintf(out, size, "it ran %lu s, %sconnected to MQTT", (unsigned long)ranSeconds,
                                mqttSeen ? "" : "never ")
                     : snprintf(out, size, "it stopped during start-up");
  if (n > 0 && (size_t)n < size && missing[0]) n += snprintf(out + n, size - n, ", sensors not found: %s", missing);
  if (n > 0 && (size_t)n < size && ending[0]) snprintf(out + n, size - n, ", ended by: %s", ending);
}
