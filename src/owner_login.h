#pragma once
// A board's owner login: user "own-<16 hex owner ID>-<this board's MAC>", password 64 hex.
// The server's claims service gives these out; see claims.py in the deploy repo.
#include <string.h>

inline bool isHex(const char* text, size_t n) {
  for (size_t i = 0; i < n; i++)
    if (!text[i] || !strchr("0123456789abcdef", text[i])) return false;
  return true;
}

inline bool isOwnerLogin(const char* user, const char* mac) {
  return strlen(user) == 33 && !strncmp(user, "own-", 4) && isHex(user + 4, 16) && user[20] == '-' && !strcmp(user + 21, mac);
}

// Splits "<user> <password>". Buffers must hold 65 characters. False leaves them unusable.
inline bool parseOwnerLogin(const char* text, const char* mac, char* user, char* password) {
  if (strlen(text) != 33 + 1 + 64 || text[33] != ' ' || !isHex(text + 34, 64)) return false;
  memcpy(user, text, 33);
  user[33] = 0;
  strcpy(password, text + 34);
  return isOwnerLogin(user, mac);
}

// Whether a login just received should be tried. A retained command is delivered again after
// each reconnect, so trying one reconnects the board only if it is new, or a minute has passed.
inline bool worthTrying(const char* user, const char* password, const char* currentUser, const char* currentPassword,
                        const char* lastTried, unsigned long msSinceTried) {
  if (!strcmp(user, currentUser) && !strcmp(password, currentPassword)) return false;
  return strcmp(password, lastTried) || msSinceTried >= 60000;
}
