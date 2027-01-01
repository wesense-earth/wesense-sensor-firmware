// What My sensors offers, grouped by what the owner wants to do. tests/commands.sh fails if the
// firmware gains a command that is not here. A group with `sensor` shows only for boards whose
// readings come from that sensor. `confirm` commands ask first, as does anything sent to several boards.
const run = (path, label, about, more) => ({ path, label, about, ...more });

const number = (label, min, max, initial) => ({ type: 'number', label, min, max, initial });
const which = { type: 'choice', label: 'Sensor', options: ['all', 'scd4x', 'scd30', 'cm1106c', 'sgp41', 'bme680', 'pms5003', 'bmp280', 'sht4x', 'aht20'] };

const scd = (chip, extra) => [
  run(`sensor/${chip}/calibrate`, 'Calibrate', 'Tell the sensor what the CO2 level around it is now. Outdoor air is about 420 ppm.', { value: number('ppm', 400, 2000, 420), confirm: true }),
  run(`sensor/${chip}/asc_enable`, 'Turn auto-calibration on', 'The sensor corrects itself over days. It needs fresh air at least weekly.'),
  run(`sensor/${chip}/asc_disable`, 'Turn auto-calibration off', 'Keep the current calibration.'),
  ...extra,
];

export const GROUPS = [
  { id: 'check', title: 'Check on it', commands: [
    run('system/status', 'Status', 'Version, power, uptime and connections.'),
    run('system/calibration_status', 'Calibration', 'Which sensors are still settling in.'),
    run('device/config/location_status', 'Location', 'The position the board reports.'),
  ] },
  { id: 'power', title: 'Restart or change power', commands: [
    run('system/restart', 'Restart', 'The board is back in about a minute.', { confirm: true }),
    run('system/power', 'Run on battery', 'Watch the battery and report its level.', { fixed: 'battery' }),
    run('system/power', 'Run on mains', 'Stop watching a battery.', { fixed: 'mains' }),
  ] },
  { id: 'update', title: 'Update firmware', commands: [
    run('system/update', 'Check for an update', 'Look for a new release now. Updates must be turned on for the board.'),
    run('system/update_mode', 'Update daily', 'The board looks for a new release by itself, once a day, and installs it. Status shows which is set.', { fixed: 'daily' }),
    run('system/update_mode', 'Update only when asked', 'The board updates only when you check for an update.', { fixed: 'manual' }),
  ] },
  { id: 'scd4x', title: 'CO2 (SCD4x)', sensor: /^SCD4/i, commands: scd('scd4x', [
    run('sensor/scd4x/asc_status', 'Check auto-calibration', 'Whether it is on.'),
    run('sensor/scd4x/pressure_compensation_status', 'Check pressure correction', 'Whether readings are corrected for air pressure.'),
    run('sensor/scd4x/pressure_compensation_apply', 'Apply pressure correction', 'Correct CO2 using the current air pressure.'),
    run('sensor/scd4x/selftest', 'Self-test', 'Ask the sensor to check itself.'),
    run('sensor/scd4x/reset', 'Reset sensor', 'Restart the sensor’s measurements.', { confirm: true }),
    run('sensor/scd4x/factory_reset', 'Factory reset sensor', 'Wipes all of the sensor’s calibration.', { confirm: true }),
  ]) },
  { id: 'scd30', title: 'CO2 (SCD30)', sensor: /^SCD30/i, commands: scd('scd30', [
    run('sensor/scd30/status', 'Sensor status', 'Current readings from the sensor itself.'),
    run('sensor/scd30/set_interval', 'Set measuring interval', 'How often the sensor measures.', { value: number('seconds', 2, 1800, 2) }),
    run('sensor/scd30/set_altitude', 'Set altitude', 'Height above sea level, to correct the readings.', { value: number('metres', 0, 10000, 0) }),
  ]) },
  { id: 'cm1106c', title: 'CO2 (CM1106-C)', sensor: /^CM1106/i, commands: [
    run('sensor/cm1106c/calibrate', 'Calibrate', 'Tell the sensor what the CO2 level around it is now. Outdoor air is about 420 ppm.', { value: number('ppm', 400, 1500, 420), confirm: true }),
    run('sensor/cm1106c/abc_enable', 'Turn auto-calibration on', 'The sensor corrects itself over 15 days. It needs fresh air at least weekly.'),
    run('sensor/cm1106c/abc_disable', 'Turn auto-calibration off', 'Keep the current calibration.'),
    run('sensor/cm1106c/status', 'Sensor status', 'Current reading from the sensor itself.'),
    run('sensor/cm1106c/serial_number', 'Serial number', 'Read the sensor’s serial number.'),
    run('sensor/cm1106c/version', 'Sensor firmware', 'Read the sensor’s own firmware version.'),
  ] },
  { id: 'gas', title: 'Air quality', sensor: /^(BME680|SGP41)/i, commands: [
    run('sensor/bme680/gas_heater', 'BME680 gas heater on', 'Measure gas resistance.', { fixed: 'ON', sensor: /^BME680/i }),
    run('sensor/bme680/gas_heater', 'BME680 gas heater off', 'Stop measuring gas resistance.', { fixed: 'OFF', sensor: /^BME680/i }),
    run('sensor/sgp41/baseline_status', 'SGP41 learning status', 'How far the VOC and NOx baselines have got.', { sensor: /^SGP41/i }),
  ] },
  { id: 'bmp280', title: 'Pressure (BMP280)', sensor: /^BMP280/i, commands: [
    run('sensor/bmp280/diagnostic', 'Diagnostic', 'Test the pressure sensor.'),
  ] },
  { id: 'sht4x', title: 'Temperature (SHT4x)', sensor: /^SHT4/i, commands: [
    run('sensor/sht4x/status', 'Which SHT4x', 'The model the board reports, and the sensor’s serial number.'),
    run('sensor/sht4x/set_model', 'Set the SHT4x model', 'Choose the chip that is fitted, or let the serial number say.', { value: { type: 'choice', label: 'Model', options: ['detect', 'SHT40', 'SHT41', 'SHT45'] } }),
  ] },
  { id: 'location', title: 'Set location', commands: [
    run('device/config/location', 'Move the sensor', 'The new position, in decimal degrees.', { value: { type: 'location' }, confirm: true }),
    run('device/config/location_reset', 'Go back to the built-in position', 'Forget a position set from here.', { confirm: true }),
  ] },
  { id: 'screen', title: 'Screen and light', commands: [
    run('device/display/on', 'Screen on', 'For boards with a screen.'),
    run('device/display/off', 'Screen off', 'For boards with a screen.'),
    run('device/display/status', 'Check the screen', 'Whether it is on.'),
    run('device/led/set', 'Light on', 'The status light.', { fixed: 'ON' }),
    run('device/led/set', 'Light off', 'The status light.', { fixed: 'OFF' }),
    run('device/led/set', 'Blink fast', 'Handy to find which board is which.', { fixed: 'BLINK_FAST' }),
    run('device/led/set', 'Blink slowly', 'The status light.', { fixed: 'BLINK_SLOW' }),
  ] },
  { id: 'data', title: 'Data and logs', commands: [
    run('system/testing_enable', 'Stop sending data', 'Testing mode: nothing is recorded until you turn it off.', { confirm: true }),
    run('system/testing_disable', 'Send data again', 'Leave testing mode.'),
    run('system/syslog_enable', 'Remote log on', 'Send the board’s log to your syslog server.'),
    run('system/syslog_disable', 'Remote log off', 'Stop sending the log.'),
    run('system/syslog_status', 'Check the remote log', 'Whether it is on, and where to.'),
  ] },
  { id: 'advanced', title: 'Advanced', commands: [
    run('system/calibration_reset', 'Reset calibration state', 'After moving a sensor, say from indoors to outdoors.', { value: which, confirm: true }),
    run('system/calibration_restart', 'Restart calibration', 'Reset and begin a new settling-in period.', { value: which, confirm: true }),
    run('system/calibration_backup', 'Back up calibration', 'Publish the calibration data to MQTT.'),
    run('system/calibration_restore', 'Restore calibration', 'Paste the data from a backup.', { value: { type: 'text', label: 'Backup data' }, confirm: true }),
  ] },
];

// A board's reply (or null where none came) as something to show.
export function readReply(raw) {
  if (raw === null) return { ok: false, text: 'No answer. The board may be asleep or offline, or its firmware may be too old to say why it refused.', facts: null };
  let reply;
  try { reply = JSON.parse(raw); } catch { return { ok: false, text: raw, facts: null }; }
  const text = String(reply.message);
  // The status is one sentence of "Name: value, Name: value".
  const parts = text.split(/, (?=[A-Z][A-Za-z ]*: )/);
  const facts = reply.command === 'system/status' && reply.status === 'SUCCESS' && parts.every((part) => part.includes(': '))
    ? parts.map((part) => [part.slice(0, part.indexOf(': ')), part.slice(part.indexOf(': ') + 2)]) : null;
  return { ok: reply.status !== 'ERROR', text, facts };
}

// Shown while a board has not answered. `seen` is when it last sent readings, every 5 minutes.
export function waitingText(seen, now) {
  if (!seen) return 'Sent. The board has sent no readings yet. The answer will appear here by itself.';
  const minutes = Math.max(0, (now - new Date(seen)) / 60000);
  if (minutes > 11) return `Sent. The board last checked in ${Math.round(minutes)} minutes ago, so it may be offline. The answer will appear here when it does.`;
  return `Sent. The board last checked in ${Math.floor(minutes)} min ago. The answer should appear here in about ${Math.max(1, Math.ceil(5 - (minutes % 5)))} min.`;
}

// What an update came to, going by the version the board reports; null while that is still open.
// The board's own result comes after a restart, when the station has stopped listening.
export const UPDATE_WAIT_MS = 600000;
export function updateOutcome(from, version, elapsedMs) {
  if (version && version !== from) return `Now running ${version}.`;
  return elapsedMs < UPDATE_WAIT_MS ? null
    : `Still running ${from}. It may already be the newest release, or the update did not install: ask for the status.`;
}
