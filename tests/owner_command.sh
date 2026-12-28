#!/bin/bash
# Owner keys: a command signed by the web page's code is accepted by the board's code, checked with
# libsodium as on the board, and nothing else is. Needs node, g++ and libsodium.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
grep -q 'cfg info board=%s version=%s id=%012llx' src/config.h || { echo "FAIL  the board does not report its ID"; exit 1; }

node --input-type=module > "$dir/signed.h" <<'JS'
import { newOwnerKey, tidyKey, topicMac, publicKey, signCommand } from './web/owner.js';
const fail = (m) => { console.error('FAIL ', m); process.exit(1); };
const key = '0123456789abcdefghjkmnpqrstvwxyz', other = 'z'.repeat(32);
const made = newOwnerKey();
if (!/^([0-9a-z]{4}-){7}[0-9a-z]{4}$/.test(made) || made === newOwnerKey()) fail(`new key ${made}`);
if (tidyKey(' 0123-4567 89AB-cdef-ghjk-mnpq-rstv-wxyz\n') !== key) fail('a typed key is read however it was typed');
for (const bad of ['', 'short', `${key}!`, 'u'.repeat(32)]) if (await publicKey(bad).then(() => true, () => false)) fail(`accepted key "${bad}"`);
if (!/^[0-9a-f]{64}$/.test(await publicKey(key)) || await publicKey(key) === await publicKey(other)) fail('public key');
if ((await publicKey(key)).includes(key)) fail('the public key shows the private one');
if (topicMac('105b2cfeff72da90') !== '90da722c5b10' || topicMac('123') !== null) fail('board ID');
const c = (name, text) => console.log(`#define ${name} ${JSON.stringify(text)}`);
const mac = 'b8f862d9201c';
c('PUB', await publicKey(key));
c('GOOD', await signCommand(key, mac, 'system/power', 'battery', 2000));
c('EMPTY', await signCommand(key, mac, 'system/status', '', 2001));
c('SPACES', await signCommand(key, mac, 'device/name/set', 'Back  shed ', 2002));
c('FUTURE', await signCommand(key, mac, 'system/restart', '', 5000 + 600001));
c('STRANGER', await signCommand(other, mac, 'system/restart', '', 3000));
c('ANOTHER_BOARD', await signCommand(key, '000000000000', 'system/restart', '', 3000));
JS

cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <sodium.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include "owner_command.h"
#include "signed.h"

static bool verify(const uint8_t* sig, const uint8_t* msg, size_t len, const uint8_t* key) {
  return crypto_sign_ed25519_verify_detached(sig, msg, len, key) == 0;
}

int main() {
  assert(sodium_init() >= 0);
  uint8_t pub[32], none[32] = {0};
  assert(sodium_hex2bin(pub, 32, PUB, 64, NULL, NULL, NULL) == 0);
  const char* mac = "b8f862d9201c";
  OwnerCommand c;
  std::string kept;   // c.value points into the text
  auto open = [&](const std::string& text, const uint8_t* key, uint64_t last, uint64_t now) {
    kept = text;
    return openOwnerCommand(kept.c_str(), mac, key, last, now, verify, c);
  };

  assert(!open(GOOD, pub, 0, 1));
  assert(!strcmp(c.path, "system/power") && !strcmp(c.value, "battery") && c.counter == 2000);
  assert(!open(EMPTY, pub, 2000, 1) && !strcmp(c.path, "system/status") && !*c.value);
  assert(!open(SPACES, pub, 0, 1) && !strcmp(c.value, "Back  shed "));

  assert(open(GOOD, none, 0, 1));                        // no owner: nothing is accepted
  assert(open(STRANGER, pub, 0, 1));
  assert(open(ANOTHER_BOARD, pub, 0, 1));
  assert(open(GOOD, pub, 2000, 1));                      // the same command again
  assert(open(GOOD, pub, 2001, 1));                      // an older one
  assert(!open(GOOD, pub, 0, 2000 + 600000));            // ten minutes on: still taken
  assert(open(GOOD, pub, 0, 2000 + 600001));             // later: too old
  assert(!open(GOOD, pub, 0, 1));                        // a little clock difference is fine
  assert(!open(FUTURE, pub, 0, 605001));
  assert(open(FUTURE, pub, 0, 5000));                    // far ahead: it would shut out later commands
  std::string changed = GOOD;
  changed.back() ^= 1;
  assert(open(changed, pub, 0, 1));                      // a changed command is refused
  changed = GOOD;
  changed[0] = changed[0] == 'a' ? 'b' : 'a';
  assert(open(changed, pub, 0, 1));
  assert(open("", pub, 0, 1) && open("system/restart", pub, 0, 1) && open(std::string(2000, 'a'), pub, 0, 1));
  assert(open(std::string(GOOD).substr(0, 128), pub, 0, 1));
  assert(open(GOOD, pub, 0, 0));                         // no clock, no way to tell an old command: refused
  // Only the owner is told why a command was refused.
  assert(open(GOOD, pub, 0, 0) && c.signedByOwner);
  assert(open(STRANGER, pub, 0, 1) && !c.signedByOwner);
  assert(!open(GOOD, pub, 0, 1) && c.signedByOwner);
  assert(open("system/restart", pub, 0, 1) && !c.signedByOwner);
  char json[64];
  jsonEscape("a \"b\" \\ c\nd\te", json, sizeof(json));
  assert(!strcmp(json, "a \\\"b\\\" \\\\ c\\nd\\u0009e"));
  jsonEscape("\"\"\"\"\"\"", json, 10);
  assert(!strcmp(json, "\\\""  "\\\""));
  puts("PASS  only the owner's new commands for this board are accepted");
}
CPP
read -r -a sodium <<< "$(pkg-config --cflags --libs libsodium)"
$CXX -std=gnu++17 -Wall -Werror -Isrc -I"$dir" "$dir/t.cpp" -o "$dir/t" "${sodium[@]}"
"$dir/t"
