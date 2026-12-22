// The pull-update command: target|build|size|sha256|url|signature
// The signature (ECDSA P-256, DER, hex) covers everything before the last '|'.
// Plain C++ so tests/ota.sh can run it on a computer.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct OtaManifest {
  char target[96];      // MQTT topic prefix of the one device this is for
  uint32_t build;       // Unix time of signing; must increase
  uint32_t size;
  uint8_t sha256[32];
  char url[201];
  uint8_t sig[80];
  size_t sigLen;
  size_t signedLen;     // how many bytes of the payload the signature covers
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

inline bool otaParseManifest(const char* payload, OtaManifest& m) {
  const char* field[6];
  size_t len[6];
  const char* p = payload;
  for (int i = 0; i < 6; i++) {
    const char* bar = strchr(p, '|');
    if ((bar == NULL) != (i == 5)) return false;
    field[i] = p;
    len[i] = bar ? (size_t)(bar - p) : strlen(p);
    if (bar) p = bar + 1;
  }
  if (!len[0] || len[0] >= sizeof(m.target) || len[4] >= sizeof(m.url)) return false;
  if (len[3] != 64 || len[5] < 16 || len[5] > 2 * sizeof(m.sig) || len[5] % 2) return false;
  if (!otaNumber(field[1], len[1], &m.build) || !otaNumber(field[2], len[2], &m.size)) return false;
  if (!otaHex(field[3], len[3], m.sha256) || !otaHex(field[5], len[5], m.sig)) return false;
  memcpy(m.target, field[0], len[0]); m.target[len[0]] = 0;
  memcpy(m.url, field[4], len[4]); m.url[len[4]] = 0;
  m.sigLen = len[5] / 2;
  m.signedLen = (size_t)(field[5] - payload) - 1;
  return true;
}

// NULL when the (already signature-checked) manifest may be applied to this device.
inline const char* otaRejectReason(const OtaManifest& m, const char* myTarget, uint32_t lastBuild, uint32_t slotSize) {
  if (strcmp(m.target, myTarget) != 0) return "signed for a different device";
  if (m.build <= lastBuild) return "not newer than the last update";
  if (m.size == 0 || m.size > slotSize) return "does not fit the update slot";
  if (strncmp(m.url, "https://", 8) != 0) return "URL is not https";
  return NULL;
}
