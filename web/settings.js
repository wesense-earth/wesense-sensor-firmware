// Reads and writes a board's settings over USB serial (protocol: src/settings.h).
const GROUPS = {
  'This sensor': { country: 'Country code (nz, au, gb)', subdivision: 'Region code (auk, vic)', location: 'Name of this sensor, e.g. office', name_prefix: 'Name shared by your sensors (optional)', deployment: 'Where it is', beetle_c6: 'Board is a DFRobot Beetle ESP32-C6' },
  'Network': { wifi_ssid: 'WiFi network', wifi_password: 'WiFi password', mqtt_server: 'MQTT server', mqtt_port: 'MQTT port', mqtt_user: 'MQTT user', mqtt_password: 'MQTT password', mqtt_tls: 'Encrypted (TLS)' },
  'Position': { latitude: 'Latitude', longitude: 'Longitude', altitude: 'Altitude in metres', gps_privacy: 'Published accuracy' },
  'Firmware updates': { update_mode: 'Updates' },
  'LoRaWAN': { lorawan_off: 'LoRaWAN', lora_region: 'Region', app_eui: 'AppEUI', dev_eui: 'DevEUI', app_key: 'AppKey' },
};
const CHOICES = {
  deployment: { 1: 'Indoor', 2: 'Outdoor', 3: 'Mixed (e.g. covered deck)' },
  mqtt_tls: { 1: 'Yes', 0: 'No' },
  beetle_c6: { 0: 'No', 1: 'Yes' },
  gps_privacy: { 2: 'About 100 m', 1: 'About 1 km', 0: 'Exact' },
  update_mode: { 0: 'Off', 1: 'When I send the MQTT command', 2: 'Automatic, checked daily' },
  lorawan_off: { 1: 'Off', 0: 'On' },
  lora_region: { '': 'Not set', AU915: 'AU915', US915: 'US915', EU868: 'EU868', AS923: 'AS923', IN865: 'IN865', KR920: 'KR920', CN470: 'CN470' },
};
const SECRET = ['wifi_password', 'mqtt_password', 'telnet_pass', 'push_password', 'app_eui', 'dev_eui', 'app_key', 'update_key'];

const $ = (id) => document.getElementById(id);
const say = (text) => { $('status').textContent = text; };
let writer, lines = [], original = {};

async function readLines(port) {
  const reader = port.readable.pipeThrough(new TextDecoderStream()).getReader();
  let pending = '';
  for (;;) {
    const { value, done } = await reader.read();
    if (done) return;
    const parts = (pending + value).split(/\r?\n/);
    pending = parts.pop();
    lines.push(...parts.filter((l) => l.startsWith('cfg ')));
  }
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// Sends one command; resolves with the reply lines once "cfg ok" arrives.
async function command(text, tries = 1, wait = 30000) {
  for (let attempt = 0; attempt < tries; attempt++) {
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

function field(key, label, value) {
  const wrap = document.createElement('label');
  wrap.textContent = label;
  let input;
  if (CHOICES[key]) {
    input = document.createElement('select');
    for (const [v, name] of Object.entries(CHOICES[key])) input.add(new Option(name, v));
    input.value = value;
  } else {
    input = document.createElement('input');
    if (SECRET.includes(key)) {
      input.type = 'password';
      input.autocomplete = 'off';
      input.placeholder = value === '*' ? 'set (leave empty to keep)' : 'not set';
    } else {
      input.value = value;
    }
  }
  input.name = key;
  wrap.append(input);
  return wrap;
}

function show(values) {
  original = values;
  const rest = new Set(Object.keys(values));
  const sections = Object.entries(GROUPS).map(([title, keys]) => {
    const set = document.createElement('fieldset');
    set.append(Object.assign(document.createElement('legend'), { textContent: title }));
    for (const [key, label] of Object.entries(keys)) {
      if (rest.delete(key)) set.append(field(key, label, values[key]));
    }
    return set;
  });
  const more = document.createElement('details');
  more.append(Object.assign(document.createElement('summary'), { textContent: 'All other settings' }));
  for (const key of rest) more.append(field(key, key, values[key]));
  $('fields').replaceChildren(...sections, more);
  $('settings').hidden = false;
}

$('connect').addEventListener('click', async () => {
  try {
    if (!navigator.serial) throw new Error('this browser cannot talk to USB devices; use Chrome or Edge');
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    writer = port.writable.getWriter();
    readLines(port).catch(() => say('Disconnected. Reload the page to connect again.'));
    say('Waiting for the board...');
    const reply = await command('get', 30, 3000);
    await sleep(500);
    const values = {};
    let info = '';
    for (const line of reply) {
      if (line.startsWith('cfg info ')) info = line.slice(9);
      else if (line.includes('=')) values[line.slice(4, line.indexOf('='))] = line.slice(line.indexOf('=') + 1);
    }
    show(values);
    say(`Connected: ${info}`);
    $('connect').hidden = true;
  } catch (e) {
    say(`Could not connect: ${e.message}`);
  }
});

$('settings').addEventListener('submit', async (event) => {
  event.preventDefault();
  let saved = 0;
  try {
    for (const input of $('fields').querySelectorAll('input, select')) {
      const secret = SECRET.includes(input.name);
      if (secret ? !input.value : input.value === original[input.name]) continue;
      say(`Saving ${input.name}...`);
      await command(`set ${input.name}=${input.value}`);
      original[input.name] = secret ? '*' : input.value;
      saved++;
    }
    await command('reboot');
    say(`Saved ${saved} setting(s). The board is restarting.`);
  } catch (e) {
    say(`Not saved: ${e.message}`);
  }
});
