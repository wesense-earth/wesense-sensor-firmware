// The settings page: reads and writes a board's settings over USB serial (protocol: src/settings.h).
import { PUBLIC_LOGIN, wantsPublicLogin, BOARDS, BOARD_KEYS, PER_SENSOR, SECRETS, KEEP_IF_EMPTY, harmless, loraSfProblem, GROUPS } from './fields.js';
import { newOwnerKey, publicKey } from './owner.js';

const $ = (id) => document.getElementById(id);
const el = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
};
const say = (text) => { $('status').textContent = text; };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const CACHE = 'wesense.settings';
let lines = [], original = {}, regions;
let link = null;       // the open connection to a board
let flashed = false;   // the board chosen has just been flashed: its settings are the next step
let need = '';   // the setting a starting board last said it lacks

// ---- Steps 1 to 3: device, firmware, flash ----
let boardId = '', version = '';
const board = () => BOARDS.find((b) => b.id === boardId);

// In the viewer's own time, naming the zone, as the map does.
const localTime = (iso) => new Intl.DateTimeFormat([], { day: 'numeric', month: 'short', year: 'numeric', hour: '2-digit', minute: '2-digit', timeZoneName: 'short' }).format(new Date(iso));

function step() {
  const ready = Boolean(board() && version);
  $('pick-firmware').disabled = !board();
  $('flash').disabled = !ready;
  $('flash').hidden = false;
  $('flash-options').hidden = true;
  const current = flashed ? 'step-settings' : !board() ? 'step-device' : !version ? 'step-firmware' : 'step-flash';
  for (const id of ['step-device', 'step-firmware', 'step-flash', 'step-settings']) $(id).classList.toggle('current', id === current);
}

function chooseBoard(id) {
  if (!BOARDS.some((b) => b.id === id)) return;
  boardId = id;
  flashed = false;
  $('pick-device').textContent = board().name;
  $('device-image').src = board().image;
  step();
  applyBoard();
  remember();
}

for (const b of BOARDS) {
  const choice = el('button', { type: 'button', className: 'choice' }, el('img', { src: b.image, alt: '', width: 150, height: 150 }), b.name);
  choice.addEventListener('click', () => { $('devices').close(); chooseBoard(b.id); });
  $('device-list').append(choice);
}
// A click on the dimmed page around a popup closes it. Not closedby="any", which Safari lacks.
for (const dialog of document.querySelectorAll('dialog')) {
  dialog.addEventListener('click', (e) => {
    const box = dialog.getBoundingClientRect();
    const outside = e.clientX < box.left || e.clientX > box.right || e.clientY < box.top || e.clientY > box.bottom;
    if (e.target === dialog && outside) dialog.close();
  });
}
$('pick-device').addEventListener('click', () => $('devices').showModal());
$('pick-firmware').addEventListener('click', () => $('versions').showModal());

// versions.json is written by tools/package.py, newest first.
async function listVersions() {
  const response = await fetch('versions.json');
  if (!response.ok) throw new Error('the list of firmware versions is missing');
  const versions = await response.json();
  for (const [channel, title] of [['production', 'Production'], ['beta', 'Beta'], ['alpha', 'Alpha']]) {
    const own = versions.filter((v) => v.channel === channel);
    const group = el('details', { open: own.includes(versions[0]) }, el('summary', {}, `${title} (${own.length || 'none yet'})`));
    for (const v of own) {
      const choice = el('button', { type: 'button', className: 'choice row' }, v.version, el('small', {}, v === versions[0] ? `${localTime(v.date)}, newest` : localTime(v.date)));
      choice.addEventListener('click', () => {
        version = v.version;
        flashed = false;
        $('pick-firmware').textContent = version;
        $('versions').close();
        step();
      });
      group.append(choice);
    }
    $('version-list').append(group);
  }
}
listVersions().catch((e) => say(`Could not load the firmware list: ${e.message}`));

function applyBoard() {
  for (const [key, value] of Object.entries(board()?.set ?? {})) {
    const input = $('settings').elements[key];
    if (input) input.value = value;
  }
}

// ---- Remembered values: this browser, and files ----
function collect() {
  const values = {};
  const passwords = $('keep').checked;
  for (const input of $('fields').querySelectorAll('input, select')) {
    if (input.value !== '' && (passwords || !SECRETS.includes(input.name))) values[input.name] = input.value;
  }
  return { board: boardId, passwords, values };
}

// Added to what is already remembered: a board never tells us its passwords, so empty fields must not wipe them.
function remember() {
  const now = collect();
  const values = { ...JSON.parse(localStorage.getItem(CACHE) ?? '{}').values, ...now.values };
  if (!now.passwords) for (const key of SECRETS) delete values[key];
  localStorage.setItem(CACHE, JSON.stringify({ ...now, values }));
}

// A single short line, as every setting is.
const plain = (v) => typeof v === 'string' && v.length <= 200 && !/[\p{Cc}\p{Cf}\p{Zl}\p{Zp}]/u.test(v);   // no hidden or reordering characters

// Puts saved values into the form. Returns how many changed.
function fill(values, skip = []) {
  let changed = 0;
  const form = $('settings').elements;
  if (values.country) { form.country.value = values.country; listRegions(); }
  for (const [key, value] of Object.entries(values)) {
    const input = form[key];
    // Board keys are hidden fields, set only by the board list: anything typed into them is sent unchecked.
    // form[key] also answers to numbers ("13" is the 14th field), which would get past every check by name.
    if (input?.name !== key || BOARD_KEYS.includes(key) || !plain(value) || skip.includes(key) || input.value === value) continue;
    input.value = value;
    changed++;
  }
  return changed;
}

// ---- Form ----
function listRegions() {
  const form = $('settings').elements;
  const list = regions[form.country.value]?.regions ?? {};
  const have = form.subdivision.value;
  form.subdivision.replaceChildren(new Option('Choose...', ''),
    ...Object.entries(list).sort((a, b) => a[1].localeCompare(b[1])).map(([code, name]) => new Option(`${name} (${code})`, code)));
  if (list[have]) form.subdivision.value = have;
}

function control(key, choices, value) {
  if (key === 'country' || key === 'subdivision') {
    const select = el('select', { name: key });
    if (key === 'country') {
      select.add(new Option('Choose...', ''));
      for (const [code, c] of Object.entries(regions).sort((a, b) => a[1].name.localeCompare(b[1].name))) select.add(new Option(`${c.name} (${code})`, code));
      select.addEventListener('change', listRegions);
    } else if (value) {
      select.add(new Option(value, value));
    }
    select.value = value;
    return select;
  }
  if (choices) {
    const select = el('select', { name: key });
    for (const [v, name] of Object.entries(choices)) select.add(new Option(name, v));
    select.value = value;
    return select;
  }
  if (SECRETS.includes(key)) {
    return el('input', { name: key, type: 'password', autocomplete: 'off', // An AppEUI of all zeros is a real value, though the board does not mark it as set.
      placeholder: value === '*' ? 'set (leave empty to keep)' : key === 'app_eui' ? 'all zeros (leave empty to keep)' : 'not set' });
  }
  // The board shows a stored key as *, which is not a value to send back.
  return el('input', { name: key, value: value === '*' ? '' : value });
}

function publicLoginButton() {
  const button = el('button', { type: 'button', className: 'quiet', textContent: 'Use the public WeSense login' });
  button.addEventListener('click', () => { fill(PUBLIC_LOGIN); remember(); mark(); });
  return el('p', {}, button, el('small', {}, ' Sends your readings to the public map. It cannot send commands to sensors.'));
}

function show(values) {
  original = values;
  const sections = [];
  for (const group of GROUPS) {
    const rows = group.fields.filter(([key]) => key in values).map(([key, label, help, choices]) =>
      el('label', {}, label, control(key, choices, values[key]), el('small', {}, help)));
    const head = group.advanced
      ? el('details', {}, el('summary', {}, group.title))
      : el('fieldset', {}, el('legend', {}, group.title));
    if (group.intro) head.append(el('p', {}, group.intro));
    head.append(el('div', { className: 'grid' }, ...rows));
    if (rows.length && group.fields.some(([key]) => key === 'mqtt_user')) head.append(publicLoginButton());
    sections.push(head);
  }
  const hidden = BOARD_KEYS.filter((key) => key in values).map((key) => el('input', { type: 'hidden', name: key, value: values[key] }));
  $('fields').replaceChildren(...sections, ...hidden);
  $('settings').hidden = false;
  listRegions();
}

// Highlights every field that differs from what the board holds.
function mark() {
  for (const input of $('fields').querySelectorAll('label input, label select')) {
    const secret = KEEP_IF_EMPTY.includes(input.name);
    input.closest('label').classList.toggle('pending', (!secret || input.value !== '') && input.value !== original[input.name]);
    input.closest('label').classList.toggle('danger', input.name === 'update_mode' && input.value === '0');
  }
}

// ---- Board messages ----
function follow() {
  if ($('autoscroll').checked) $('log').scrollTop = $('log').scrollHeight;
}
$('autoscroll').addEventListener('change', follow);
$('log-box').addEventListener('toggle', follow);
$('log-size').addEventListener('click', () => {
  const big = $('log').classList.toggle('big');
  $('log-size').textContent = big ? 'Smaller window' : 'Bigger window';
  follow();
});

// ---- Connection ----
// Pulls the reset line and lets go, as pressing the board's reset button. esptool-js's own
// "hard reset" only lets go, which leaves a freshly flashed board sitting in its flasher.
async function restartBoard(port) {
  await port.setSignals({ dataTerminalReady: false, requestToSend: true });
  await sleep(100);
  await port.setSignals({ requestToSend: false });
}

function log(text) {
  $('log').textContent = ($('log').textContent + text).slice(-200000);
  follow();
}

function showLog() {
  $('log-box').hidden = false;
  $('log-box').open = true;
  $('restart').disabled = $('disconnect').disabled = !link;
}

function usb() {
  if (!navigator.serial) throw new Error('this browser cannot talk to USB devices; use Brave, Firefox, Edge, Opera or Chrome on a computer');
  return navigator.serial;
}

async function readLines(reader) {
  const decoder = new TextDecoder();
  let pending = '';
  for (;;) {
    const { value, done } = await reader.read();
    if (done) return;
    const parts = (pending + decoder.decode(value, { stream: true })).split(/\r?\n/);
    pending = parts.pop();
    for (const line of parts) {
      if (line.startsWith('cfg need ')) need = line.split(' ')[2];
      if (line.startsWith('cfg ')) lines.push(line);
    }
    // Everything the board prints, so there is always something to see.
    log(parts.map((l) => `${l}\n`).join(''));
  }
}

// The browser asks which port every time: the board there a moment ago may not be the one meant now.
// Only straight after a flash is the port already known.
async function openLink(known) {
  if (link) return;
  const port = known ?? await usb().requestPort();
  try {
    await port.open({ baudRate: 115200 });
  } catch (e) {
    throw new Error(`that port would not open (${e.message}). Close anything else using it, then try again`);
  }
  const mine = link = { port, reader: port.readable.getReader(), writer: port.writable.getWriter() };
  mine.reading = readLines(mine.reader).catch(() => {}).finally(() => {
    mine.reader.releaseLock();
    if (link === mine) closeLink().then(() => say('The board was disconnected.'));
  });
  showLog();
}

// Frees the port, and drops the settings form: it showed a board that is no longer connected.
async function closeLink() {
  if (!link) return;
  const { port, reader, writer, reading } = link;
  link = null;
  await reader.cancel().catch(() => {});   // already errored if the board was unplugged
  await reading;
  writer.releaseLock();
  await port.close().catch(() => {});
  $('settings').hidden = true;
  $('connect').hidden = false;
  showLog();
}

// Sends one command; resolves with the reply lines once "cfg ok" arrives.
async function command(text, tries = 1, wait = 30000, waiting = () => {}) {   // a busy board can take a while
  // One line is one command, so a value must not be able to start another.
  if (/[\x00-\x1f\x7f]/.test(text)) throw new Error('a value contains a line break or other control character');
  for (let attempt = 0; attempt < tries; attempt++) {
    waiting(Math.round(attempt * wait / 1000));
    lines = [];
    if (!link) throw new Error('the board is not connected');
    await link.writer.write(new TextEncoder().encode(`wesense ${text}\n`));
    for (const end = Date.now() + wait; Date.now() < end; await sleep(50)) {
      const error = lines.find((l) => l.startsWith('cfg error'));
      if (error) throw new Error(error.slice(10));
      if (lines.includes('cfg ok')) return lines;
    }
  }
  throw new Error('the board did not answer');
}

// `done` says what has just happened, and stays in front of the messages while the board starts.
async function connect(done = '', port) {
  $('connect').disabled = $('logs').disabled = true;
  try {
    regions ??= await (await fetch('regions.json')).json();
    await openLink(port);
    $('status').scrollIntoView({ behavior: 'smooth', block: 'center' });
    const reply = await command('get', 60, 3000, (s) => say(`${done}Waiting for the board to answer (${s} s). It can take a moment for the board to restart.`));
    await sleep(500);
    const values = {};
    let info = '';
    for (const line of reply) {
      if (line.startsWith('cfg info ')) info = line.slice(9);
      else if (line.includes('=')) values[line.slice(4, line.indexOf('='))] = line.slice(line.indexOf('=') + 1);
    }
    show(values);
    // A board already set up keeps its own type unless it was just flashed as another one.
    if (done || !values.country) applyBoard();
    $('own-says').textContent = '';
    $('connect').hidden = true;
    const saved = JSON.parse(localStorage.getItem(CACHE) ?? '{}').values;
    // A new board gets everything remembered; one already set up only what it is missing.
    const skip = values.country ? [...PER_SENSOR, ...Object.keys(values).filter((k) => values[k] !== '')] : PER_SENSOR;
    let filled = saved ? fill(saved, skip) : 0;
    const form = $('settings').elements;
    if (form.mqtt_user && wantsPublicLogin(values, { mqtt_server: form.mqtt_server.value, mqtt_user: form.mqtt_user.value })) {
      filled += fill(PUBLIC_LOGIN);
    }
    mark();
    say(`${done}The board is ready: ${info}. The form shows what is on the board; passwords and keys show only as set or not set.`
      + (filled ? ` Highlighted: ${filled} field(s) filled in for you, not on the board until you save.` : ''));
    $('settings').scrollIntoView({ behavior: 'smooth' });
  } catch (e) {
    say(`${done}Could not connect: ${e.message}`);
  } finally {
    $('connect').disabled = $('logs').disabled = false;
  }
}
$('connect').addEventListener('click', () => connect());

$('logs').addEventListener('click', async () => {
  try {
    await openLink();
    showLog();
    $('log-box').scrollIntoView({ behavior: 'smooth' });
  } catch (e) {
    say(`Could not connect: ${e.message}`);
  }
});
$('disconnect').addEventListener('click', async () => { await closeLink(); say('Disconnected.'); });
$('restart').addEventListener('click', () => restartBoard(link.port));
$('download-log').addEventListener('click', () => download('wesense-board-log.txt', $('log').textContent, 'text/plain'));

// ---- Owner key ----
// The key is private: this page never remembers it and only its public key goes to a board.
const ownSays = (text) => { $('own-says').textContent = text; };
$('own-new').addEventListener('click', () => {
  $('own-key').value = newOwnerKey();
  ownSays('Write this key down or save it now, before you use it. It is shown only here.');
});
$('own-copy').addEventListener('click', async () => {
  await navigator.clipboard.writeText($('own-key').value);
  ownSays('Copied. Paste it somewhere safe.');
});
$('own-save').addEventListener('click', () => download('wesense-owner-key.txt', `${$('own-key').value}\n`, 'text/plain'));
$('own-load').addEventListener('change', async (event) => {
  try {
    const key = (await event.target.files[0].text()).trim();
    await publicKey(key);   // throws unless it is a whole owner key
    $('own-key').value = key;
    ownSays('Key loaded. Press “Use this key for this board”.');
  } catch (e) {
    ownSays(e.message);
  }
  event.target.value = '';
});
$('own-use').addEventListener('click', async () => {
  try {
    if (!$('settings').elements.owner_key) throw new Error('This board\'s firmware has no owner key: flash the latest version first.');
    fill({ owner_key: await publicKey($('own-key').value) });
    mark();
    ownSays('Public key filled in (highlighted). Save to put it on the board.');
  } catch (e) {
    ownSays(e.message);
  }
});

// ---- Flashing ----
$('flash').addEventListener('click', () => {
  $('flash').hidden = true;
  $('flash-options').hidden = false;
});
$('flash-now').addEventListener('click', () => {
  $('flash-summary').textContent = `${version} will be written to your ${board().name}`
    + '. Your browser will then ask which port it is on.'
    + ($('erase').checked ? ' Everything on it is erased first, saved settings included.' : ' Its saved settings are kept.');
  $('confirm-flash').showModal();
});

async function fetchOk(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url} could not be downloaded`);
  return response;
}

$('flash-yes').addEventListener('click', async () => {
  $('confirm-flash').close();
  const busy = ['pick-device', 'pick-firmware', 'flash-now', 'connect', 'logs'];
  let written = false, port;
  try {
    port = await usb().requestPort();   // asked straight from the click, as browsers require
    for (const id of busy) $(id).disabled = true;
    await closeLink();
    $('progress').hidden = false;
    $('progress').value = 0;
    showLog();
    say('Downloading the firmware...');
    const base = `firmware/${version}/`;
    const build = (await (await fetchOk(`${base}manifest-${board().env}.json`)).json()).builds[0];
    const fileArray = await Promise.all(build.parts.map(async (part) =>
      ({ address: part.offset, data: new Uint8Array(await (await fetchOk(base + part.path)).arrayBuffer()) })));
    const { ESPLoader, Transport } = await import('./esptool.js');
    const transport = new Transport(port, false);
    try {
      say('Connecting to the board...');
      const terminal = { clean() {}, write: log, writeLine: (t) => log(`${t}\n`) };
      const loader = new ESPLoader({ transport, baudrate: 115200, romBaudrate: 115200, terminal });
      await loader.main();
      if (loader.chip.CHIP_NAME !== build.chipFamily) {
        await restartBoard(port);
        throw new Error(`this board is an ${loader.chip.CHIP_NAME}, but you chose ${board().name}. Nothing was written`);
      }
      const total = fileArray.reduce((sum, f) => sum + f.data.length, 0);
      await loader.writeFlash({
        fileArray, flashSize: 'keep', flashMode: 'keep', flashFreq: 'keep', eraseAll: $('erase').checked, compress: true,
        reportProgress: (index, written, size) => {
          const before = fileArray.slice(0, index).reduce((sum, f) => sum + f.data.length, 0);
          $('progress').value = (before + fileArray[index].data.length * written / size) / total;
          say(`Flashing: ${Math.round($('progress').value * 100)}%. Keep the board plugged in.`);
        },
      });
      await restartBoard(port);
    } finally {
      await transport.disconnect();
    }
    flashed = true;
    written = true;
    step();
  } catch (e) {
    step();
    say(`Flashing did not finish: ${e.message}.`);
  } finally {
    $('progress').hidden = true;
    for (const id of busy) $(id).disabled = false;
    $('pick-firmware').disabled = !board();
  }
  if (!written) return;
  say(`Flashed ${version}. The board is restarting...`);
  await sleep(2000);   // the port is not there while the board resets
  await connect(`Flashed ${version}. `, port);
});

$('settings').addEventListener('input', () => { remember(); mark(); });
$('keep').addEventListener('change', remember);

function download(name, text, type) {
  const anchor = el('a', { download: name, href: URL.createObjectURL(new Blob([text], { type })) });
  anchor.click();
  URL.revokeObjectURL(anchor.href);
}
$('save-file').addEventListener('click', () => download('wesense-settings.json', JSON.stringify(collect(), null, 2), 'application/json'));

// An on-page list rather than confirm(), which browsers cut short: every change can be scrolled to.
function confirmChanges(keys, values) {
  // In full and quoted, so nothing is hidden and a value cannot pose as part of the question.
  $('changes').replaceChildren(...keys.map((k) => el('li', {}, `${k} = ${SECRETS.includes(k) ? '(hidden)' : JSON.stringify(values[k])}`)));
  const dialog = $('confirm');
  dialog.returnValue = '';   // Esc must not repeat the last answer
  dialog.showModal();
  return new Promise((resolve) => dialog.addEventListener('close', () => resolve(dialog.returnValue === 'yes'), { once: true }));
}

$('load-file').addEventListener('change', async (event) => {
  try {
    const saved = JSON.parse(await event.target.files[0].text());
    chooseBoard(saved.board);
    const form = $('settings').elements;
    const risky = Object.keys(saved.values).filter((k) => !harmless(k) && !BOARD_KEYS.includes(k) && form[k]?.name === k
      && plain(saved.values[k]) && form[k].value !== saved.values[k]);
    const accept = !risky.length || await confirmChanges(risky, saved.values);
    const loaded = fill(saved.values, accept ? [] : risky);
    mark();
    say(`Loaded ${loaded} setting(s). Highlighted fields are not on the board until you save.`);
  } catch (e) {
    say(`Could not load that file: ${e.message}`);
  }
  event.target.value = '';
});

// Updates set to Never cannot be undone from afar, so saving that asks first.
function confirmNever() {
  const dialog = $('confirm-never');
  dialog.returnValue = '';
  dialog.showModal();
  return new Promise((resolve) => dialog.addEventListener('close', () => resolve(dialog.returnValue === 'yes'), { once: true }));
}

$('settings').addEventListener('submit', async (event) => {
  event.preventDefault();
  const form = $('settings').elements;
  const problem = loraSfProblem(form.lora_region?.value, form.lora_sf?.value);
  if (problem) return say(problem);
  if (form.update_mode?.value === '0' && original.update_mode !== '0' && !await confirmNever()) {
    return say('Nothing saved. Choose another "Update over WiFi" setting, then save.');
  }
  remember();
  let saved = 0;
  $('save').disabled = true;
  try {
    const changed = [...$('fields').querySelectorAll('input, select')].filter((input) => {
      const keepIfEmpty = KEEP_IF_EMPTY.includes(input.name);
      return keepIfEmpty ? input.value : input.value !== original[input.name];
    });
    for (const input of changed) {
      say(`Saving ${saved + 1} of ${changed.length}: ${input.name}...`);
      await command(`set ${input.name}=${input.value}`);
      original[input.name] = input.value;
      mark();
      saved++;
    }
    await command('reboot');
    need = '';
    $('log-box').open = true;
    say(`Saved ${saved} setting(s). Restarting the board...`);
    await sleep(3000);   // so the answer comes from the restarted board
    await command('get', 60, 3000, (s) => say(`Saved ${saved} setting(s). Waiting for the board to start (${s} s)...`));
    say(need ? `Saved, but the board still needs ${need}. Fill it in and save again.` : `Done: ${saved} setting(s) saved, the board has restarted and is running.`);
  } catch (e) {
    say(`Stopped after saving ${saved} setting(s): ${e.message}`);
  }
  $('save').disabled = false;
});

const before = JSON.parse(localStorage.getItem(CACHE) ?? '{}');
$('keep').checked = before.passwords ?? false;
step();
