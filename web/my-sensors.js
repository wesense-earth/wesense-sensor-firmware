// Commands for the boards that have the owner's keys. They are signed here; the station only passes
// them on, so a key never leaves the browser.
import { ownerKey, signCommand, topicMac, boardLabel } from './owner.js';
import { pictureFor } from './fields.js';
import { GROUPS, readReply, waitingText, updateOutcome } from './commands.js';

const $ = (id) => document.getElementById(id);
const say = (text) => { $('says').textContent = text; };
const element = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
};
const button = (textContent, click, props = {}) => {
  const node = element('button', { type: 'button', textContent, ...props });
  node.addEventListener('click', click);
  return node;
};

// Keys in use, each only with the station it was added for: a link can name any station. Remembered ones are also in IndexedDB, as CryptoKeys that cannot be exported.
let keys = [];
let boards = [];
const ticked = new Set();    // board topics
const LOG = 'wesense-my-sensors-log';
let results = new Map();   // board topic -> what was sent to it and what came back, newest first
let open = 'check';          // the group on show

const database = () => new Promise((resolve, reject) => {
  const request = indexedDB.open('wesense-my-sensors', 1);
  request.onupgradeneeded = () => request.result.createObjectStore('keys', { keyPath: 'public' });
  request.onsuccess = () => resolve(request.result);
  request.onerror = () => reject(request.error);
});
async function stored(mode, use) {
  const db = await database();
  return new Promise((resolve, reject) => {
    const work = db.transaction('keys', mode);
    const request = use(work.objectStore('keys'));
    work.oncomplete = () => { db.close(); resolve(request.result); };
    work.onerror = () => reject(work.error);
  });
}

const station = () => new URL($('station').value).origin;

// `to` is the station a key is tied to, never whatever the Station box says at that moment.
async function post(to, path, body) {
  const response = await fetch(new URL(path, to), {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  });
  const answer = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(answer.error ?? `The station answered ${response.status}.`);
  return answer;
}

let asked = 0;   // only the latest search is shown

// A station other than the usual one is named wherever a key is handed to it.
function showStation() {
  const usual = station() === 'https://map.wesense.earth';
  $('add-key').textContent = usual ? 'Add key' : `Add key for ${station()}`;
  if (!usual) $('where').open = true;
}

async function refresh() {
  const search = ++asked;
  boards = [];
  draw();
  showStation();
  const here = keys.filter((key) => key.station === station());
  if (!here.length) return say('');
  say('Looking for your sensors...');
  try {
    const found = [];
    for (const key of here) {
      const answer = await post(key.station, '/api/owner/boards', { owner: key.public });
      found.push(...answer.boards.map((board) => ({ ...board, key })));
    }
    if (found.some((b) => !b.sensors)) throw new Error('This station runs an older map service. Its operator needs to update it.');
    if (search !== asked) return;
    boards = found.sort((a, b) => a.name.localeCompare(b.name));
    for (const board of boards) {
      for (const entry of results.get(board.topic) ?? []) {
        if (entry.pending && entry.ticket) follow(board, entry);
        if (entry.watch) watch(board, entry);
      }
    }
    for (const topic of ticked) if (!boards.some((b) => b.topic === topic)) ticked.delete(topic);
    if (boards.length === 1) ticked.add(boards[0].topic);
    say(boards.length ? '' : 'No boards with this key on this station yet. A board appears once it has your key and has connected.');
  } catch (e) {
    if (search !== asked) return;
    say(e.message);
  }
  draw();
}

const ago = (time) => {
  if (!time) return 'no readings yet';
  const minutes = Math.max(0, Math.round((Date.now() - new Date(time)) / 60000));
  if (minutes < 60) return `seen ${minutes} min ago`;
  return minutes < 48 * 60 ? `seen ${Math.round(minutes / 60)} h ago` : `seen ${Math.round(minutes / 1440)} days ago`;
};

const clock = (time) => new Date(time).toLocaleString([], { day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit' });

// The running log under a board: what was sent and what came back, newest first.
function resultBox(topic) {
  const entries = results.get(topic);
  if (!entries?.length) return '';
  return element('ol', { className: 'results' }, ...entries.map((result) => {
    const when = [`sent ${clock(result.sent)}`, result.at && `answered ${clock(result.at)}`].filter(Boolean).join(', ');
    const box = element('li', { className: `result${result.ok === false ? ' failed' : ''}` },
      element('strong', { textContent: `${result.pending || result.watch ? '…' : result.ok ? '✓' : '✗'} ${result.label}` }),
      element('small', { textContent: when }));
    if (result.facts) {
      box.append(element('dl', {}, ...result.facts.flatMap(([name, value]) => [element('dt', { textContent: name }), element('dd', { textContent: value })])));
    } else if (result.text) box.append(element('p', { textContent: result.text }));
    return box;
  }), element('li', {}, button('Clear log', () => { results.delete(topic); save(); drawBoards(); }, { className: 'quiet' })));
}

function drawBoards() {
  const filter = $('filter').value.toLowerCase();
  $('list').replaceChildren(...boards.filter((b) => boardLabel(b).toLowerCase().includes(filter)).map((board) => {
    const tick = element('input', { type: 'checkbox', checked: ticked.has(board.topic) });
    tick.addEventListener('change', () => { if (tick.checked) ticked.add(board.topic); else ticked.delete(board.topic); draw(); });
    const about = [`firmware ${board.version}`, ago(board.seen), keys.length > 1 && board.key.name].filter(Boolean).join(' · ');
    return element('li', {}, element('label', {}, tick,
      element('img', { src: pictureFor(board.board), alt: '' }),
      element('span', {}, element('strong', { textContent: boardLabel(board) }), element('small', { textContent: about }))),
    resultBox(board.topic));
  }));
}

// The boards a command goes to: the ticked ones that have the sensor it is for.
const targets = (sensor) => boards.filter((b) => ticked.has(b.topic) && (!sensor || b.sensors.some((s) => sensor.test(s))));
// Whether to offer it at all: some ticked board (or, with none ticked, some board) has the sensor.
const offered = (sensor) => !sensor || boards.some((b) => (!ticked.size || ticked.has(b.topic)) && b.sensors.some((s) => sensor.test(s)));

// The log is kept in this browser for remembered keys, so an answer can be collected later.
function save() {
  const kept = new Set(keys.filter((key) => key.remembered).map((key) => key.public));
  const log = [...results].map(([topic, entries]) => [topic, entries.filter((entry) => kept.has(entry.key))]);
  localStorage.setItem(LOG, JSON.stringify(Object.fromEntries(log.filter(([, entries]) => entries.length))));
}

function settle(board, entry, outcome) {
  Object.assign(entry, { facts: null, at: Date.now() }, outcome, { pending: false });
  if (entry.update && entry.ok) {
    Object.assign(entry, { watch: { from: board.version, since: Date.now() },
      text: 'The board is checking for a newer release. Watching its version for the result...' });
    watch(board, entry);
  }
  save();
  drawBoards();
}

const watched = new WeakSet();
async function watch(board, entry) {
  if (watched.has(entry)) return;
  watched.add(entry);
  while (entry.watch) {
    await new Promise((resolve) => setTimeout(resolve, 15000));
    let found, trouble = '';
    try {
      const answer = await post(board.key.station, '/api/owner/boards', { owner: board.key.public });
      found = answer.boards.find((b) => b.topic === board.topic);
    } catch (e) {
      trouble = ` The station could not be asked: ${e.message}`;
    }
    const shown = boards.find((b) => b.topic === board.topic);
    if (found && shown) Object.assign(shown, found);   // its version and type in the list
    const outcome = updateOutcome(entry.watch.from, found?.version, Date.now() - entry.watch.since);
    if (outcome) {
      entry.text = outcome + trouble;
      delete entry.watch;
      save();
    }
    drawBoards();
  }
}

// A sleeping board answers when it next wakes. The station holds the answer; this asks for it.
const followed = new WeakSet();
async function follow(board, entry) {
  if (followed.has(entry)) return;
  followed.add(entry);
  for (;;) {
    await new Promise((resolve) => setTimeout(resolve, 5000));
    try {
      const answer = await post(board.key.station, '/api/owner/reply', { ticket: entry.ticket });
      if (answer.reply === null && answer.waiting) continue;
      return settle(board, entry, { ...readReply(answer.reply), ...(answer.at && { at: answer.at }) });
    } catch (e) {
      return settle(board, entry, { ok: false, text: e.message });
    }
  }
}

// What to say while a board has not answered, going by when it last sent readings.
async function sleeping(board) {
  try {
    const answer = await post(board.key.station, '/api/owner/boards', { owner: board.key.public });
    return waitingText(answer.boards.find((b) => b.topic === board.topic)?.seen, Date.now());
  } catch (e) {
    return `Sent. Could not ask the station when the board last checked in: ${e.message}`;
  }
}

async function send(command, value, to) {
  say('');
  if ((command.confirm || to.length > 1)
    && !confirm(`${command.label}${value ? ` (${value})` : ''}: send to ${to.map(boardLabel).join(', ')}?`)) return;
  const label = `${command.label}${command.value && value ? `: ${value}` : ''}`;
  const queue = to.map((board) => {
    const entry = { key: board.key.public, label, sent: Date.now(), text: 'Waiting for the board...', pending: true, update: command.path === 'system/update' };
    results.set(board.topic, [entry, ...(results.get(board.topic) ?? [])].slice(0, 20));
    return [board, entry];
  });
  save();
  drawBoards();
  // A few at a time: the station holds a broker connection for each one it is waiting on.
  await Promise.all(Array.from({ length: 4 }, async () => {
    for (let next = queue.shift(); next; next = queue.shift()) {
      const [board, entry] = next;
      try {
        const mac = topicMac(board.topic.split('_').pop());
        const message = await signCommand(board.key, mac, command.path, value);
        const sent = await post(board.key.station, '/api/owner/command', { topic: board.topic, message });
        if (!sent.ticket) {
          settle(board, entry, readReply(sent.reply));
          continue;
        }
        Object.assign(entry, { ticket: sent.ticket, text: await sleeping(board) });
        save();
        drawBoards();
        follow(board, entry);
      } catch (e) {
        settle(board, entry, { ok: false, text: e.message });
      }
    }
  }));
}

function input(spec) {
  if (spec.type === 'number') {
    const field = element('input', { type: 'number', min: spec.min, max: spec.max, value: spec.initial, required: true, step: 1 });
    return { nodes: [element('label', {}, spec.label, field)], read: () => field.value };
  }
  if (spec.type === 'choice') {
    const field = element('select', {}, ...spec.options.map((o) => element('option', { textContent: o })));
    return { nodes: [element('label', {}, spec.label, field)], read: () => field.value };
  }
  if (spec.type === 'location') {
    const at = (name, limit) => element('input', { type: 'number', min: -limit, max: limit, step: 'any', required: true, ariaLabel: name });
    const latitude = at('Latitude', 90), longitude = at('Longitude', 180);
    return { nodes: [element('label', {}, 'Latitude', latitude), element('label', {}, 'Longitude', longitude)],
      read: () => JSON.stringify({ latitude: Number(latitude.value), longitude: Number(longitude.value) }) };
  }
  const field = element('input', { required: true });
  return { nodes: [element('label', {}, spec.label, field)], read: () => field.value };
}

// One command: what it does, what it needs, and a button saying how many boards it goes to.
function commandRow(command, group) {
  const sensor = command.sensor ?? group.sensor;
  const field = command.value && input(command.value);
  const count = targets(sensor).length;
  const form = element('form', { className: 'command' },
    element('div', {}, element('strong', { textContent: command.label }), element('small', { textContent: command.about })),
    ...(field?.nodes ?? []),
    element('button', { className: 'quiet', disabled: !count, textContent: !count ? 'Tick a board first' : count > 1 ? `Send to ${count} boards` : 'Send' }));
  form.addEventListener('submit', (event) => {
    event.preventDefault();
    send(command, field ? field.read() : command.fixed ?? '', targets(sensor));
  });
  return form;
}

function otherCommand() {
  const path = element('input', { placeholder: 'system/status', required: true, pattern: '(system|device|sensor)(/[a-z0-9_]+){1,2}' });
  const value = element('input');
  const form = element('form', { className: 'command' },
    element('div', {}, element('strong', { textContent: 'Any other command' }), element('small', { textContent: 'Type the command and its value.' })),
    element('label', {}, 'Command', path), element('label', {}, 'Value', value),
    element('button', { className: 'quiet', disabled: !targets().length, textContent: 'Send' }));
  form.addEventListener('submit', (event) => {
    event.preventDefault();
    send({ label: path.value, path: path.value, confirm: true }, value.value, targets());
  });
  return form;
}

function drawCommands() {
  const groups = GROUPS.filter((g) => offered(g.sensor) && g.commands.some((c) => offered(c.sensor)));
  const group = groups.find((g) => g.id === open) ?? groups[0];
  $('groups').replaceChildren(...groups.map((g) => button(g.title, () => { open = g.id; drawCommands(); },
    { className: 'quiet', ariaPressed: String(g === group) })));
  $('commands').replaceChildren(element('h3', { textContent: group.title }),
    ...group.commands.filter((c) => offered(c.sensor)).map((c) => commandRow(c, group)),
    ...(group.id === 'advanced' ? [otherCommand()] : []));
}

function draw() {
  $('keys').replaceChildren(...keys.map((key) => element('li', {}, `${key.name} `,
    element('small', { textContent: `${key.remembered ? 'remembered on this computer' : 'until you close this page'}${key.station === station() ? '' : `, for ${key.station}`}` }),
    ...(key.station === station() ? [] : [button(`Use with ${station()}`, async () => {
      key.station = station();
      if (key.remembered) await stored('readwrite', (store) => store.put(key));
      refresh();
    })]),
    button('Forget', async () => {
      await stored('readwrite', (store) => store.delete(key.public));
      keys = keys.filter((k) => k !== key);
      for (const [topic, entries] of results) results.set(topic, entries.filter((e) => e.key !== key.public));
      save();
      refresh();
    }, { className: 'quiet' }))));
  $('add').open = !keys.length;
  $('mine').hidden = !boards.length;
  $('filter').hidden = $('all').hidden = boards.length < 2;
  if (!boards.length) return;
  drawBoards();
  drawCommands();
}

$('station').value = new URLSearchParams(location.search).get('station') ?? 'https://map.wesense.earth';
$('station').addEventListener('change', refresh);
$('refresh').addEventListener('click', refresh);
$('filter').addEventListener('input', drawBoards);
$('all').addEventListener('click', () => {
  const every = boards.every((b) => ticked.has(b.topic));
  for (const b of boards) if (every) ticked.delete(b.topic); else ticked.add(b.topic);
  draw();
});
$('show').addEventListener('change', () => { $('key').type = $('show').checked ? 'text' : 'password'; });
$('load').addEventListener('change', async (event) => {
  try {
    const key = (await event.target.files[0].text()).trim();
    await ownerKey(key);   // throws unless it is a whole owner key
    $('key').value = key;
    say('Key loaded. Press "Add key".');
  } catch (e) {
    say(e.message);
  }
  event.target.value = '';
});
$('open').addEventListener('submit', async (event) => {
  event.preventDefault();
  try {
    const key = { ...await ownerKey($('key').value), name: $('name').value.trim() || `Key ${keys.length + 1}`, remembered: $('remember').checked, station: station() };
    if (key.remembered) await stored('readwrite', (store) => store.put(key));
    else if (keys.some((k) => k.public === key.public && k.remembered)) await stored('readwrite', (store) => store.delete(key.public));
    keys = [...keys.filter((k) => k.public !== key.public), key];
    $('key').value = $('name').value = '';
    await refresh();
  } catch (e) {
    say(e.message);
  }
});

try {
  keys = await stored('readonly', (store) => store.getAll());
  results = new Map(Object.entries(JSON.parse(localStorage.getItem(LOG) ?? '{}')));
  // Closed before the station had answered: there is nothing to ask it for
  for (const entry of [...results.values()].flat()) {
    if (entry.pending && !entry.ticket) Object.assign(entry, { pending: false, ok: false, text: 'The page was closed before the station answered.' });
  }
} catch (e) {
  say(`This browser would not open the saved keys: ${e.message}`);
}
await refresh();
