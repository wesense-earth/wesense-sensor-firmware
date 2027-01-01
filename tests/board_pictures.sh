#!/bin/sh
# Every board on the flasher has its picture, every board My sensors can be told about finds one,
# and every picture is credited.
cd "$(dirname "$0")/.." && exec node --input-type=module -e '
import { BOARDS, pictureFor } from "./web/fields.js";
import assert from "node:assert";
import { existsSync, readFileSync } from "node:fs";
const credits = readFileSync("web/boards/credits.html", "utf8");
for (const b of BOARDS) {
  assert.ok(existsSync(`web/${b.image}`), `${b.id}: ${b.image} is missing`);
  assert.ok(!b.image.endsWith("generic.svg"), `${b.id} has no picture`);
  if (b.image.endsWith(".webp")) assert.ok(credits.includes(b.image.split("/")[1]), `${b.image} is not credited`);
}
// The names the station stores (BOARD_TYPE_MAP in the ingester) for the types protobuf_encoder_v2.h sends.
for (const [model, id] of [["ESP32 DevKit", "esp32"], ["LilyGo T-Beam", "tbeam"], ["LilyGo T-Beam v0.7", "tbeam"],
  ["LilyGo T3 S3", "tbeams3"], ["ESP32-S3 DevKit", "s3"], ["ESP32-C3 DevKit", "c3"], ["RAK3312", "rak3312"], ["ESP32-C5 DevKit", "c5"], ["ESP32-C6 DevKit", "c6"],
  ["DFRobot ESP32-C6 Beetle", "beetle"], ["WeSense solar node", "solar"]]) {
  assert.equal(pictureFor(model), BOARDS.find((b) => b.id === id).image, model);
}
assert.equal(pictureFor(""), "boards/generic.svg");
console.log("PASS  board pictures");
'
