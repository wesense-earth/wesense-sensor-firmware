#!/bin/sh
# What My sensors says while it waits: for a sleeping board's answer, and for an update to land.
cd "$(dirname "$0")/.." && exec node --input-type=module -e '
import assert from "node:assert";
import { waitingText, updateOutcome } from "./web/commands.js";
const now = Date.parse("2026-01-01T00:00:00Z");
assert.match(waitingText(new Date(now - 120000), now), /appear here in about 3 min/);
assert.equal(updateOutcome("v1", "v1", 30000), null);
assert.equal(updateOutcome("v1", undefined, 30000), null);
assert.equal(updateOutcome("v1", "v2", 30000), "Now running v2.");
assert.equal(updateOutcome("v1", "v2", 3600000), "Now running v2.");
assert.match(updateOutcome("v1", "v1", 600000), /^Still running v1\. /);
console.log("PASS  My sensors wording");
'
