#!/bin/bash
# Host test: a command signed by tools/ota.py parses in ota_manifest.h, its signature verifies,
# and the acceptance rules refuse what they should. Needs g++, python3 and openssl.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
openssl ecparam -name prime256v1 -genkey -noout -out "$dir/key.pem"
openssl ec -in "$dir/key.pem" -pubout -out "$dir/pub.pem" 2>/dev/null
python3 - "$dir" <<'PY'
import sys, pathlib
sys.path.insert(0, "tools")
import ota
d = pathlib.Path(sys.argv[1])
ota.KEY = d / "key.pem"
cmd = ota.manifest("wesense/v2/wifi/nz/auk/office_a1b2", 1800000000, b"x" * 1000, "https://example.org/fw/a.bin")
body, sig = cmd.rsplit("|", 1)
(d / "cmd").write_text(cmd)
(d / "body").write_text(body)
(d / "sig").write_bytes(bytes.fromhex(sig))
PY
openssl dgst -sha256 -verify "$dir/pub.pem" -signature "$dir/sig" "$dir/body" >/dev/null
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <stdio.h>
#include <string>
#include "ota_manifest.h"
int main(int, char** argv) {
  const std::string cmd = argv[1], me = "wesense/v2/wifi/nz/auk/office_a1b2";
  OtaManifest m;
  assert(otaParseManifest(cmd.c_str(), m));
  assert(m.build == 1800000000u && m.size == 1000 && m.signedLen == cmd.rfind('|'));
  assert(!otaRejectReason(m, me.c_str(), 1799999999u, 2000));
  assert(otaRejectReason(m, "wesense/v2/wifi/nz/auk/shed_ffff", 0, 2000));   // another device
  assert(otaRejectReason(m, me.c_str(), 1800000000u, 2000));            // replay
  assert(otaRejectReason(m, me.c_str(), 1900000000u, 2000));            // downgrade
  assert(otaRejectReason(m, me.c_str(), 0, 999));                       // too big
  strcpy(m.url, "http://example.org/a.bin");
  assert(otaRejectReason(m, me.c_str(), 0, 2000));                      // plain http
  assert(!otaParseManifest("", m));
  assert(!otaParseManifest((cmd + "|x").c_str(), m));
  assert(!otaParseManifest(cmd.substr(0, cmd.rfind('|')).c_str(), m));
  assert(!otaParseManifest((cmd + "z").c_str(), m));
  assert(!otaParseManifest(("t|99999999999|1|" + std::string(64, 'a') + "|u|" + std::string(20, 'a')).c_str(), m));
  assert(!otaParseManifest((std::string(96, 't') + cmd).c_str(), m));
  puts("PASS  OTA command signing, parsing and acceptance");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -I. "$dir/t.cpp" -o "$dir/t"
"$dir/t" "$(cat "$dir/cmd")"
