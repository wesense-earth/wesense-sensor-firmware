#!/bin/bash
# Owner keys: the flasher must derive the logins the server's claims service expects. Needs node.
set -eu
cd "$(dirname "$0")/.."
grep -q 'cfg info board=%s version=%s id=%012llx' src/config.h || { echo "FAIL  the board does not report its ID"; exit 1; }
node --input-type=module <<'JS'
import { newOwnerKey, tidyKey, topicMac, boardLogin, portable } from './web/owner.js';
const fail = (m) => { console.error('FAIL ', m); process.exit(1); };
const key = '0123456789abcdefghjkmnpqrstvwxyz';
// Values from the server's claims service for this key and board.
const login = await boardLogin(key, '1c20d962f8b8');
if (login.mqtt_user !== 'own-3df304166891e8c9-b8f862d9201c') fail(`user ${login.mqtt_user}`);
if (login.mqtt_password !== '771298ad88c7ecc24c6440b4b43aab0ca5b701e8e7e2a0c8346e06377b82d054') fail(`password ${login.mqtt_password}`);
if (topicMac('105b2cfeff72da90') !== '90da722c5b10') fail('C6 board ID');
if (topicMac('123') !== null) fail('a bad ID gives nothing');
const made = newOwnerKey();
if (!/^([0-9a-z]{4}-){7}[0-9a-z]{4}$/.test(made) || made === newOwnerKey()) fail(`new key ${made}`);
if (tidyKey(made).length !== 32) fail('a new key is long enough for the server');
if (tidyKey(' 0123-4567 89AB-cdef-ghjk-mnpq-rstv-wxyz\n') !== key) fail('a typed key is read however it was typed');
for (const bad of ['', 'short', `${key}!`]) if (await boardLogin(bad, '1c20d962f8b8').then(() => true, () => false)) fail(`accepted key "${bad}"`);
const kept = portable({ wifi_ssid: 'x', ...login });
if (JSON.stringify(kept) !== '{"wifi_ssid":"x"}') fail(`a board's own login is carried to other boards: ${Object.keys(kept)}`);
const shared = { mqtt_user: 'me', mqtt_password: 'p' };
if (JSON.stringify(portable(shared)) !== JSON.stringify(shared)) fail('a login any board can use is kept');
console.log('PASS  owner keys give the logins the server expects');
JS
