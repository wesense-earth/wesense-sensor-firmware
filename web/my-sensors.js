// Commands for the boards that have the owner's keys. They are signed here; the station only passes
// them on, so a key never leaves the browser.
import { ownerKey, signCommand, topicMac, boardLabel } from './owner.js';
import { GROUPS, readReply } from './commands.js';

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
const results = new Map();   // board topic -> what to show under it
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

function resultBox(topic) {
  const result = results.get(topic);
  if (!result) return '';
  const box = element('div', { className: `result${result.ok === false ? ' failed' : ''}` },
    element('strong', { textContent: `${result.ok === undefined ? '…' : result.ok ? '✓' : '✗'} ${result.label}` }));
  if (result.facts) {
    box.append(element('dl', {}, ...result.facts.flatMap(([name, value]) => [element('dt', { textContent: name }), element('dd', { textContent: value })])));
  } else if (result.text) box.append(element('p', { textContent: result.text }));
  return box;
}

function drawBoards() {
  const filter = $('filter').value.toLowerCase();
  $('list').replaceChildren(...boards.filter((b) => boardLabel(b).toLowerCase().includes(filter)).map((board) => {
    const tick = element('input', { type: 'checkbox', checked: ticked.has(board.topic) });
    tick.addEventListener('change', () => { if (tick.checked) ticked.add(board.topic); else ticked.delete(board.topic); draw(); });
    const about = [`firmware ${board.version}`, ago(board.seen), keys.length > 1 && board.key.name].filter(Boolean).join(' · ');
    return element('li', {}, element('label', {}, tick,
      element('span', {}, element('strong', { textContent: boardLabel(board) }), element('small', { textContent: about }))),
    resultBox(board.topic));
  }));
}

// The boards a command goes to: the ticked ones that have the sensor it is for.
const targets = (sensor) => boards.filter((b) => ticked.has(b.topic) && (!sensor || b.sensors.some((s) => sensor.test(s))));
// Whether to offer it at all: some ticked board (or, with none ticked, some board) has the sensor.
const offered = (sensor) => !sensor || boards.some((b) => (!ticked.size || ticked.has(b.topic)) && b.sensors.some((s) => sensor.test(s)));

// A sleeping board answers when it next wakes. The station holds the answer; this asks for it.
async function follow(board, ticket, shown) {
  while (results.get(board.topic) === shown) {   // until a newer command takes its place
    await new Promise((resolve) => setTimeout(resolve, 5000));
    let result;
    try {
      const answer = await post(board.key.station, '/api/owner/reply', { ticket });
      if (answer.reply === null && answer.waiting) continue;
      result = readReply(answer.reply);
    } catch (e) {
      result = { ok: false, text: e.message };
    }
    if (results.get(board.topic) !== shown) return;
    results.set(board.topic, { label: shown.label, ...result });
    drawBoards();
    return;
  }
}

async function send(command, value, to) {
  say('');
  if ((command.confirm || to.length > 1)
    && !confirm(`${command.label}${value ? ` (${value})` : ''}: send to ${to.map(boardLabel).join(', ')}?`)) return;
  const label = `${command.label}${command.value && value ? `: ${value}` : ''}`;
  for (const board of to) results.set(board.topic, { label, text: 'Waiting for the board...' });
  drawBoards();
  const queue = [...to];
  // A few at a time: the station holds a broker connection for each one it is waiting on.
  await Promise.all(Array.from({ length: 4 }, async () => {
    for (let board = queue.shift(); board; board = queue.shift()) {
      let result;
      try {
        const mac = topicMac(board.topic.split('_').pop());
        const message = await signCommand(board.key, mac, command.path, value);
        const sent = await post(board.key.station, '/api/owner/command', { topic: board.topic, message });
        result = sent.ticket
          ? { text: 'Sent. No answer yet: a sleeping board answers when it next wakes, within about 5 minutes.', ticket: sent.ticket }
          : readReply(sent.reply);
      } catch (e) {
        result = { ok: false, text: e.message };
      }
      const shown = { label, ...result };
      results.set(board.topic, shown);
      drawBoards();
      if (shown.ticket) follow(board, shown.ticket, shown);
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
} catch (e) {
  say(`This browser would not open the saved keys: ${e.message}`);
}
await refresh();
