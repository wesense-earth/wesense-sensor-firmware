#!/bin/sh
# Every command the firmware acts on is on My sensors, and nothing there is unknown to it.
cd "$(dirname "$0")/.." && exec node --input-type=module -e '
import { readFileSync } from "node:fs";
import { GROUPS } from "./web/commands.js";
const src = readFileSync("src/main.cpp", "utf8");
const body = (name) => { const at = src.search(new RegExp(`^void ${name}\\([^;\n]*\\{`, "m")); if (at < 0) throw new Error(name); return src.slice(at, src.indexOf("\n}", at)); };
const handlers = { processSystemCommand: ["system", "commandPath"], handleSCD4xCommand: ["sensor/scd4x"], handleSCD30Command: ["sensor/scd30"],
  handleCM1106CCommand: ["sensor/cm1106c"], handleSGP41Command: ["sensor/sgp41"], handleBME680Command: ["sensor/bme680"], handleBMP280Command: ["sensor/bmp280"],
  handleSHT4xCommand: ["sensor/sht4x"],
  handleLEDCommand: ["device/led"], handleConfigCommand: ["device/config"], handleDisplayCommand: ["device/display"] };
const firmware = new Set();
for (const [name, [prefix, word = "action"]] of Object.entries(handlers))
  for (const [, action] of body(name).matchAll(new RegExp(`${word} == "(\\w+)"`, "g"))) firmware.add(`${prefix}/${action}`);
// Accepted by the firmware but does nothing yet.
for (const path of ["system/factory_reset", "sensor/sgp41/reset", "device/config/debug"]) firmware.delete(path);
const page = new Set(GROUPS.flatMap((g) => g.commands.map((c) => c.path)));
const missing = [...firmware].filter((p) => !page.has(p)), unknown = [...page].filter((p) => !firmware.has(p));
if (missing.length || unknown.length) { console.error("FAIL  missing from the page:", missing, "not in the firmware:", unknown); process.exit(1); }
console.log(`PASS  all ${firmware.size} commands are on My sensors`);
'
