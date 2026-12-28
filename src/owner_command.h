#pragma once
// Commands from the board's owner. The board holds the owner's public key; a command is obeyed only
// with that key's signature, over the board's own ID, and newer than the last one obeyed.
// Sent as "<signature, 128 hex> <counter> <command path> <value>"; web/owner.js signs them.
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct OwnerCommand {
  uint64_t counter;    // the sender's clock in milliseconds
  char path[64];
  const char* value;   // points into the text given
};

typedef bool (*Ed25519Verify)(const uint8_t* signature, const uint8_t* message, size_t length, const uint8_t* key);

// Returns NULL and fills `out`, or why the text is refused. nowMs is 0 while the clock is not set.
inline const char* openOwnerCommand(const char* text, const char* mac, const uint8_t* key, uint64_t lastCounter,
                                    uint64_t nowMs, Ed25519Verify verify, OwnerCommand& out) {
  static const char PREFIX[] = "wesense-command\n";
  static char message[1200];
  uint8_t any = 0, signature[64];
  for (int i = 0; i < 32; i++) any |= key[i];
  if (!any) return "this board has no owner";
  size_t n = strlen(text), head = sizeof(PREFIX) - 1 + strlen(mac) + 1;
  if (n < 130 || text[128] != ' ' || head + n - 129 > sizeof(message)) return "not a signed command";
  for (int i = 0; i < 128; i++)
    if (!strchr("0123456789abcdef", text[i])) return "not a signed command";
  for (int i = 0; i < 64; i++) {
    char byte[3] = {text[2 * i], text[2 * i + 1], 0};
    signature[i] = (uint8_t)strtoul(byte, NULL, 16);
  }
  const char* body = text + 129;
  memcpy(message, PREFIX, sizeof(PREFIX) - 1);
  memcpy(message + sizeof(PREFIX) - 1, mac, strlen(mac));
  message[head - 1] = '\n';
  memcpy(message + head, body, n - 129);
  if (!verify(signature, (const uint8_t*)message, head + n - 129, key)) return "not signed by this board's owner";
  char* end;
  out.counter = strtoull(body, &end, 10);
  const char* path = end + 1;
  const char* space = *end == ' ' ? strchr(path, ' ') : NULL;
  if (!space || space == path || (size_t)(space - path) >= sizeof(out.path)) return "not a signed command";
  memcpy(out.path, path, space - path);
  out.path[space - path] = 0;
  out.value = space + 1;
  if (out.counter <= lastCounter) return "already obeyed, or older than one that was";
  if (!nowMs) return "the board's clock is not set yet, so it cannot tell how old this is";
  if (nowMs > out.counter + 600000ULL || out.counter > nowMs + 600000ULL)
    return "sent at the wrong time: check the sender's clock";
  return NULL;
}
