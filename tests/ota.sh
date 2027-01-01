#!/bin/bash
# Host test: a list signed by tools/release.py parses in src/ota_manifest.h, its signatures verify,
# and the acceptance rules refuse what they should. Needs g++, python3 and openssl.
set -eu
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
openssl ecparam -name prime256v1 -genkey -noout -out "$dir/key.pem"
openssl ec -in "$dir/key.pem" -pubout -out "$dir/pub.pem" 2>/dev/null
python3 -B - "$dir" <<'PY'
import sys, pathlib
sys.path.insert(0, "tools")
import release
d = pathlib.Path(sys.argv[1])
for b in release.BOARDS:
    (d / f"wesense-{b}-app.bin").write_bytes(b.encode() * 100)
release.sign_folder(d / "key.pem", d, "1800000000")
assert len(release.public_der(d / "key.pem")) == 91     # the size of the update_key setting
body, sig = (d / "manifest-esp32c6.txt").read_text().strip().rsplit("|", 1)
(d / "body").write_text(body); (d / "sig").write_bytes(bytes.fromhex(sig))
image = (d / "wesense-esp32c6-update.bin").read_bytes()
(d / "app").write_bytes(image[:-512]); (d / "appsig").write_bytes(image[-512:].rstrip(b"\0"))
PY
openssl dgst -sha256 -verify "$dir/pub.pem" -signature "$dir/sig" "$dir/body" >/dev/null
openssl dgst -sha256 -verify "$dir/pub.pem" -signature "$dir/appsig" "$dir/app" >/dev/null
cat > "$dir/t.cpp" <<'CPP'
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include <string>
#include "ota_manifest.h"
int main(int, char** argv) {
  const std::string list = argv[1];
  OtaManifest m;
  assert(otaParseManifest(list.c_str(), m));
  assert(m.build == 1800000000u && m.size == 7 * 100 + 512 && m.signedLen == list.rfind('|'));
  assert(!strcmp(m.file, "wesense-esp32c6-update.bin"));
  assert(!otaRejectReason(m, "esp32c6", 1799999999u, 0, 2000));
  assert(otaRejectReason(m, "esp32c3", 0, 0, 2000));                  // another board
  assert(otaRejectReason(m, "esp32c6", 1800000000u, 0, 2000));        // same release
  assert(otaRejectReason(m, "esp32c6", 1900000000u, 0, 2000));        // downgrade
  assert(otaRejectReason(m, "esp32c6", 0, 1800000000u, 2000));        // failed its trial before
  assert(otaRejectReason(m, "esp32c6", 0, 0, 999));                   // too big
  assert(!otaParseManifest("", m));
  assert(!otaParseManifest((list + "|x").c_str(), m));
  assert(!otaParseManifest(list.substr(0, list.rfind('|')).c_str(), m));
  assert(!otaParseManifest((list + "z").c_str(), m));
  const std::string tail = "|" + std::string(20, 'a'), sha = "|" + std::string(64, 'a') + "|";
  assert(!otaParseManifest(("b|99999999999|1" + sha + "f" + tail).c_str(), m));
  assert(!otaParseManifest(("b|1|1" + sha + "../f" + tail).c_str(), m));       // not a plain file name
  assert(!otaParseManifest(("b|1|1" + sha + "https://x/f" + tail).c_str(), m));
  assert(!strcmp(updateModeSetting("daily"), "2") && !strcmp(updateModeSetting("manual"), "1"));
  assert(!updateModeSetting("") && !updateModeSetting("2") && !updateModeSetting("off"));
  char story[160];
  otaTrialStory(story, sizeof(story), 42, true, "scd4x sht4x", "crash");
  assert(!strcmp(story, "it ran 42 s, connected to MQTT, sensors not found: scd4x sht4x, ended by: crash"));
  otaTrialStory(story, sizeof(story), 600, false, "", "");            // ending not known
  assert(!strcmp(story, "it ran 600 s, never connected to MQTT"));
  otaTrialStory(story, sizeof(story), 0, false, "", "watchdog");
  assert(!strcmp(story, "it stopped during start-up, ended by: watchdog"));
  puts("PASS  release list signing, parsing, acceptance and the failed-trial record");
}
CPP
$CXX -std=gnu++11 -Wall -Werror -Isrc "$dir/t.cpp" -o "$dir/t"
"$dir/t" "$(cat "$dir/manifest-esp32c6.txt")"
