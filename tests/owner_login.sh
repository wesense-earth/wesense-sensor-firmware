#!/bin/bash
# Host test for owner_login.h: a board takes over the network only a login that is its own. Needs g++.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "owner_login.h"
int main() {
  char user[65], pass[65];
  const char* mac = "b8f862d9201c";
#define PW "771298ad88c7ecc24c6440b4b43aab0ca5b701e8e7e2a0c8346e06377b82d054"
  assert(parseOwnerLogin("own-3df304166891e8c9-b8f862d9201c " PW, mac, user, pass));
  assert(!strcmp(user, "own-3df304166891e8c9-b8f862d9201c") && !strcmp(pass, PW));
  const char* bad[] = {
    "", "own-3df304166891e8c9-b8f862d9201c", "mqttuser " PW,
    "own-3df304166891e8c9-000000000000 " PW,          // another board's
    "own-3df304166891e8cz-b8f862d9201c " PW,
    "own-3df304166891e8c9-b8f862d9201c short",
    "own-3df304166891e8c9-b8f862d9201c " PW "0",
    "own-3df304166891e8c9-b8f862d9201c " PW " extra",
    "own-3df304166891e8c9-b8f862d9201c  " PW,
  };
  for (const char* text : bad) assert(!parseOwnerLogin(text, mac, user, pass));
  assert(isOwnerLogin("own-3df304166891e8c9-b8f862d9201c", mac));
  assert(!isOwnerLogin("mqttuser", mac) && !isOwnerLogin("", mac));
  // A retained command comes back on every subscribe: the same login must not be tried again at once.
  const char* U = "own-3df304166891e8c9-b8f862d9201c";
  assert(worthTrying(U, PW, "mqttuser", "x", "", 0));
  assert(!worthTrying(U, PW, U, PW, "", 0));                       // already the board's login
  assert(!worthTrying(U, PW, "mqttuser", "x", PW, 59999));         // just tried
  assert(worthTrying(U, PW, "mqttuser", "x", PW, 60000));          // again later, once approved
  assert(worthTrying(U, PW, "mqttuser", "x", "another", 1));
  puts("PASS  owner logins");
}
CPP
$CXX -std=gnu++17 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t"
