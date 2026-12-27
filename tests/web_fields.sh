#!/bin/bash
# The settings page explains every setting the firmware has, and no others. Needs node.
set -eu
cd "$(dirname "$0")/.."
node --check web/settings.js
node --input-type=module <<'JS'
import { readFileSync } from 'node:fs';
import { BOARDS, BOARD_KEYS, PER_SENSOR, SECRETS, HARMLESS, harmless, loraSfProblem, GROUPS } from './web/fields.js';
const have = [...readFileSync('src/config.h', 'utf8').matchAll(/S_[A-Z]+\("([a-z0-9_]+)"/g)].map((m) => m[1]).sort();
const shown = [...GROUPS.flatMap((g) => g.fields.map((f) => f[0])), ...BOARD_KEYS].sort();
const fail = (m) => { console.error('FAIL ', m); process.exit(1); };
if (have.join() !== shown.join()) fail(`missing: ${have.filter((k) => !shown.includes(k))}; unknown or twice: ${shown.filter((k, i) => !have.includes(k) || shown[i - 1] === k)}`);
for (const key of [...PER_SENSOR, ...SECRETS, ...HARMLESS, ...BOARDS.flatMap((b) => Object.keys(b.set))]) if (!have.includes(key)) fail(`no setting called ${key}`);
for (const key of ['mqtt_server', 'update_url', 'update_key', 'app_key', 'lorawan_off', 'wifi_password', 'telnet_pass']) if (harmless(key)) fail(`${key} must ask before loading from a file`);
const regions = JSON.parse(readFileSync('web/regions.json', 'utf8'));
if (!regions.nz.regions.auk) fail('nz-auk is not in regions.json');
if (!loraSfProblem('US915', '10')) fail('US915 cannot use SF10');
for (const [region, sf] of [['US915', '9'], ['US915', '0'], ['AU915', '12'], ['', '0']]) if (loraSfProblem(region, sf)) fail(`${region} SF${sf} is fine`);
console.log('PASS  settings page covers every setting');
JS
