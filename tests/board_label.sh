#!/bin/sh
# A board's line on My sensors. One odd announcement must not stop the list from showing.
cd "$(dirname "$0")/.." && exec node --input-type=module -e '
import { boardLabel } from "./web/owner.js";
import assert from "node:assert";
assert.equal(boardLabel({ name: "Office", board: "ESP32-C6 DevKit", topic: "x/office_105b2cfeff72da90" }), "Office · ESP32-C6 DevKit · ID …5b10");
assert.equal(boardLabel({ name: "Odd", board: "", topic: "x/odd_0011223344556677" }), "Odd");
console.log("PASS  board labels");
'
