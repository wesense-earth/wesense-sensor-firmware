#!/bin/sh
# A board's reply is shown as done or not done, with the status as a list of facts.
cd "$(dirname "$0")/.." && exec node --input-type=module -e '
import assert from "node:assert";
import { readReply } from "./web/commands.js";
const reply = (status, message) => JSON.stringify({ command: "system/status", status, message, timestamp: "x" });
const s = readReply(reply("SUCCESS", "Device: office_1, Version: v1, Last failed update: no space, nothing changed, Uptime: 66s"));
assert.deepStrictEqual([s.ok, s.facts], [true, [["Device", "office_1"], ["Version", "v1"], ["Last failed update", "no space, nothing changed"], ["Uptime", "66s"]]]);
assert.deepStrictEqual(readReply(reply("ERROR", "Refused: the clock is wrong")), { ok: false, text: "Refused: the clock is wrong", facts: null });
assert.deepStrictEqual(readReply(reply("SUCCESS", "SCD30 ASC enabled")).facts, null);
assert.strictEqual(readReply(reply("INFO", "Received.")).ok, true);
assert.deepStrictEqual(readReply("{broken"), { ok: false, text: "{broken", facts: null });
assert.strictEqual(readReply(null).ok, false);
console.log("PASS  replies are read");
'
