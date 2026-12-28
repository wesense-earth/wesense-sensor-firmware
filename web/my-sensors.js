// Commands for the boards that have this owner key. They are signed here; the station only passes
// them on, so the key never leaves the browser.
import { publicKey, signCommand, topicMac } from './owner.js';

const $ = (id) => document.getElementById(id);
const say = (text) => { $('says').textContent = text; };
const element = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
};
const COMMANDS = [
  ['system/status', '', 'Status'],
  ['system/update', '', 'Check for an update'],
  ['system/power', 'battery', 'Run on battery'],
  ['system/power', 'mains', 'Run on mains'],
  ['system/restart', '', 'Restart'],
];

async function post(path, body) {
  const response = await fetch(new URL(path, $('station').value), {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  });
  const answer = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(answer.error ?? `The station answered ${response.status}.`);
  return answer;
}

async function send(board, reply, path, value) {
  reply.textContent = 'Waiting for the board...';
  try {
    const mac = topicMac(board.topic.split('_').pop());
    const message = await signCommand($('key').value, mac, path, value);
    const answer = await post('/api/owner/command', { topic: board.topic, message });
    reply.textContent = answer.reply ?? 'No reply. The board may be asleep or offline.';
  } catch (e) {
    reply.textContent = e.message;
  }
}

function card(board) {
  const reply = element('pre');
  const buttons = COMMANDS.map(([path, value, label]) => {
    const button = element('button', { type: 'button', className: 'quiet', textContent: label });
    button.addEventListener('click', () => send(board, reply, path, value));
    return button;
  });
  const path = element('input', { placeholder: 'system/status', required: true, pattern: '(system|device|sensor)(/[a-z0-9_]+){1,2}' });
  const value = element('input');
  const other = element('form', {}, element('label', {}, 'Command', path), element('label', {}, 'Value', value),
    element('p', {}, element('button', { className: 'quiet', textContent: 'Send' })));
  other.addEventListener('submit', (event) => { event.preventDefault(); send(board, reply, path.value, value.value); });
  return element('fieldset', {}, element('legend', { textContent: [board.name, board.board, `ID …${topicMac(board.topic.split('_').pop()).slice(-4)}`].filter(Boolean).join(' · ') }),
    element('p', {}, element('code', { textContent: board.topic }), ` — firmware ${board.version}`),
    element('div', { className: 'buttons' }, ...buttons),
    element('details', {}, element('summary', { textContent: 'Other command' }), other), reply);
}

$('station').value = new URLSearchParams(location.search).get('station') ?? 'https://map.wesense.earth';
$('show').addEventListener('change', () => { $('key').type = $('show').checked ? 'text' : 'password'; });
$('load').addEventListener('change', async (event) => {
  try {
    const key = (await event.target.files[0].text()).trim();
    await publicKey(key);   // throws unless it is a whole owner key
    $('key').value = key;
    say('Key loaded.');
  } catch (e) {
    say(e.message);
  }
  event.target.value = '';
});
$('open').addEventListener('submit', async (event) => {
  event.preventDefault();
  say('Looking for your sensors...');
  $('boards').replaceChildren();
  try {
    const { boards } = await post('/api/owner/boards', { owner: await publicKey($('key').value) });
    $('boards').replaceChildren(...boards.map(card));
    say(boards.length ? '' : 'No boards with this key on this station yet. A board appears once it has your key (step 1 above) and has connected.');
  } catch (e) {
    say(e.message);
  }
});
