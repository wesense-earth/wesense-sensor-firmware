// The settings page: reads and writes a board's settings over USB serial (protocol: src/settings.h).
import { BOARDS, BOARD_KEYS, PER_SENSOR, SECRETS, harmless, GROUPS } from './fields.js';

const $ = (id) => document.getElementById(id);
const el = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
};
const say = (text) => { $('status').textContent = text; };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const CACHE = 'wesense.settings';
let writer, lines = [], original = {}, regions;
let need = '';   // the setting a starting board last said it lacks

// ---- Steps 1 to 3: device, firmware, flash ----
let boardId = '', version = '';
const board = () => BOARDS.find((b) => b.id === boardId);

function step() {
  $('pick-firmware').disabled = !board();
  const ready = Boolean(board() && version);
  $('install').hidden = !ready;
  $('no-flash').hidden = ready;
  if (ready) $('install').manifest = `firmware/${version}/manifest-${board().env}.json`;
  for (const [id, current] of [['step-device', !board()], ['step-firmware', Boolean(board() && !version)], ['step-flash', ready]]) $(id).classList.toggle('current', current);
}

function chooseBoard(id) {
  if (!BOARDS.some((b) => b.id === id)) return;
  boardId = id;
  $('pick-device').textContent = board().name;
  $('device-image').src = board().image;
  step();
  applyBoard();
  remember();
}

for (const b of BOARDS) {
  const choice = el('button', { type: 'button', className: 'choice' }, el('img', { src: b.image, alt: '', width: 64, height: 64 }), b.name);
  choice.addEventListener('click', () => { $('devices').close(); chooseBoard(b.id); });
  $('device-list').append(choice);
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
      const choice = el('button', { type: 'button', className: 'choice row' }, v.version, el('small', {}, v === versions[0] ? `${v.date}, newest` : v.date));
      choice.addEventListener('click', () => {
        version = v.version;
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
    return el('input', { name: key, type: 'password', autocomplete: 'off', placeholder: value === '*' ? 'set (leave empty to keep)' : 'not set' });
  }
  // The board shows a stored key as *, which is not a value to send back.
  return el('input', { name: key, value: value === '*' ? '' : value });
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
    sections.push(head);
  }
  const hidden = BOARD_KEYS.filter((key) => key in values).map((key) => el('input', { type: 'hidden', name: key, value: values[key] }));
  $('fields').replaceChildren(...sections, ...hidden);
  $('settings').hidden = false;
  listRegions();
  applyBoard();
}

// Highlights every field that differs from what the board holds.
function mark() {
  for (const input of $('fields').querySelectorAll('label input, label select')) {
    const secret = SECRETS.includes(input.name) || input.name === 'update_key';   // empty means "keep"
    input.closest('label').classList.toggle('pending', (!secret || input.value !== '') && input.value !== original[input.name]);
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

// ---- Serial ----
async function readLines(port) {
  const reader = port.readable.pipeThrough(new TextDecoderStream()).getReader();
  let pending = '';
  for (;;) {
    const { value, done } = await reader.read();
    if (done) return;
    const parts = (pending + value).split(/\r?\n/);
    pending = parts.pop();
    for (const line of parts) {
      if (line.startsWith('cfg need ')) need = line.split(' ')[2];
      if (line.startsWith('cfg ')) lines.push(line);
    }
    // Everything the board prints, so there is always something to see.
    const log = $('log');
    log.textContent = (log.textContent + parts.map((l) => `${l}\n`).join('')).slice(-200000);
    follow();
  }
}

// Sends one command; resolves with the reply lines once "cfg ok" arrives.
async function command(text, tries = 1, wait = 30000, waiting = () => {}) {   // a busy board can take a while
  // One line is one command, so a value must not be able to start another.
  if (/[\x00-\x1f\x7f]/.test(text)) throw new Error('a value contains a line break or other control character');
  for (let attempt = 0; attempt < tries; attempt++) {
    waiting(Math.round(attempt * wait / 1000));
    lines = [];
    await writer.write(new TextEncoder().encode(`wesense ${text}\n`));
    for (const end = Date.now() + wait; Date.now() < end; await sleep(50)) {
      const error = lines.find((l) => l.startsWith('cfg error'));
      if (error) throw new Error(error.slice(10));
      if (lines.includes('cfg ok')) return lines;
    }
  }
  throw new Error('the board did not answer');
}

$('connect').addEventListener('click', async () => {
  try {
    if (!navigator.serial) throw new Error('this browser cannot talk to USB devices; use Brave, Firefox, Edge, Opera or Chrome on a computer');
    regions ??= await (await fetch('regions.json')).json();
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    writer = port.writable.getWriter();
    readLines(port).catch(() => say('Disconnected. Reload the page to connect again.'));
    $('log-box').hidden = false;
    $('log-box').open = true;
    const reply = await command('get', 60, 3000, (s) => say(`Waiting for the board to answer (${s} s). A starting board can take a minute or two.`));
    await sleep(500);
    const values = {};
    let info = '';
    for (const line of reply) {
      if (line.startsWith('cfg info ')) info = line.slice(9);
      else if (line.includes('=')) values[line.slice(4, line.indexOf('='))] = line.slice(line.indexOf('=') + 1);
    }
    show(values);
    $('connect').hidden = true;
    const saved = JSON.parse(localStorage.getItem(CACHE) ?? '{}').values;
    // A new board gets everything remembered; one already set up only what it is missing.
    const skip = values.country ? [...PER_SENSOR, ...Object.keys(values).filter((k) => values[k] !== '')] : PER_SENSOR;
    const filled = saved ? fill(saved, skip) : 0;
    mark();
    say(`Connected: ${info}. The form shows what is on the board; passwords and keys show only as set or not set.`
      + (filled ? ` Highlighted: ${filled} field(s) filled in from last time, not on the board until you save.` : ''));
  } catch (e) {
    say(`Could not connect: ${e.message}`);
  }
});

$('settings').addEventListener('input', () => { remember(); mark(); });
$('keep').addEventListener('change', remember);

$('save-file').addEventListener('click', () => {
  const link = el('a', { download: 'wesense-settings.json', href: URL.createObjectURL(new Blob([JSON.stringify(collect(), null, 2)], { type: 'application/json' })) });
  link.click();
  URL.revokeObjectURL(link.href);
});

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

$('settings').addEventListener('submit', async (event) => {
  event.preventDefault();
  remember();
  let saved = 0;
  $('save').disabled = true;
  try {
    const changed = [...$('fields').querySelectorAll('input, select')].filter((input) => {
      // An empty password or key means "keep what is on the board".
      const keepIfEmpty = SECRETS.includes(input.name) || input.name === 'update_key';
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
chooseBoard(before.board);
step();
