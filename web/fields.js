// What the settings page shows: every setting in src/config.h, grouped and explained.
// tests/web_fields.sh fails if one is missing here.

export const BOARDS = [
  { id: 'esp32', name: 'ESP32 DevKit / WROOM-32', env: 'esp32', set: {}, image: 'boards/esp32.webp', models: ['ESP32 DevKit'] },
  { id: 'tbeam', name: 'LilyGO T-Beam v0.7 / v1.x', env: 'esp32', set: {}, image: 'boards/tbeam.webp', models: ['LilyGo T-Beam', 'LilyGo T-Beam v0.7'] },
  { id: 's3', name: 'ESP32-S3 DevKit', env: 'esp32s3', set: { tbeam_t3s3: '0', rak3312: '0' }, image: 'boards/s3.webp', models: ['ESP32-S3 DevKit'] },
  { id: 'tbeams3', name: 'LilyGO T-Beam T3 S3 v1.2', env: 'esp32s3', set: { tbeam_t3s3: '1', rak3312: '0' }, image: 'boards/tbeams3.webp', models: ['LilyGo T3 S3'] },
  { id: 'rak3312', name: 'RAK3312 WisBlock', env: 'esp32s3', set: { tbeam_t3s3: '0', rak3312: '1' }, image: 'boards/rak3312.webp', models: ['RAK3312'] },
  { id: 'c3', name: 'ESP32-C3', env: 'esp32c3', set: {}, image: 'boards/c3.webp', models: ['ESP32-C3 DevKit'] },
  { id: 'c5', name: 'ESP32-C5 DevKit', env: 'esp32c5', set: {}, image: 'boards/c5.webp', models: ['ESP32-C5 DevKit'] },
  { id: 'solar', name: 'WeSense solar node', env: 'esp32c6', set: { beetle_c6: '0', solar_node: '1', battery: '1' }, image: 'boards/solar.webp', models: ['WeSense solar node'] },
  { id: 'c6', name: 'ESP32-C6 (generic)', env: 'esp32c6', set: { beetle_c6: '0', solar_node: '0' }, image: 'boards/c6.webp', models: ['ESP32-C6 DevKit'] },
  { id: 'beetle', name: 'DFRobot Beetle ESP32-C6', env: 'esp32c6', set: { beetle_c6: '1', solar_node: '0' }, image: 'boards/beetle.webp', models: ['DFRobot ESP32-C6 Beetle'] },
];

// The picture for a board as the station names it; the drawing is for boards there is no picture of.
export const pictureFor = (model) => {
  const found = BOARDS.find((b) => b.models?.includes(model));
  return found ? found.image : 'boards/generic.svg';
};

// Set by the board list, so not shown as questions.
export const BOARD_KEYS = ['beetle_c6', 'rak3312', 'solar_node', 'tbeam_t3s3'];
// Different on every sensor, so never carried from one to another.
export const PER_SENSOR = ['location', 'node_info', 'latitude', 'longitude', 'altitude', 'dev_eui', 'app_eui', 'app_key'];
export const SECRETS = ['wifi_password', 'mqtt_password', 'telnet_pass', 'push_password', 'app_eui', 'dev_eui', 'app_key'];
// The board shows these only as set or not, so an empty field means "keep what is there".
export const KEEP_IF_EMPTY = [...SECRETS, 'update_key', 'owner_key'];

// Loading a settings file asks before changing anything not listed here (or not a sensor switch, no_*):
// the rest could redirect or take control of a sensor, or collect its passwords. New settings ask by default.
export const HARMLESS = ['country', 'subdivision', 'name_prefix', 'location', 'deployment', 'node_info', 'node_info_url',
  'latitude', 'longitude', 'altitude', 'gps_time', 'gmt_offset', 'dst_offset', 'battery', 'battery_pin', 'above_3000m', 'sht4x_model', 'bmp5_model', 'mic_clk', 'mic_data', 'lora_sf'];
export const harmless = (key) => key.startsWith('no_') || HARMLESS.includes(key);

// The WeSense server's published login. It can send readings and nothing else, so it is no secret.
export const PUBLIC_LOGIN = { mqtt_server: 'mqtt.wesense.earth', mqtt_user: 'public-sensor', mqtt_password: 'wesense-public' };
// Filled in by itself only for a board not set up yet, with no login of its own, going to that server.
export const wantsPublicLogin = (board, form) => !board.country && !board.mqtt_user && !form.mqtt_user
  && form.mqtt_server === PUBLIC_LOGIN.mqtt_server;

// The US band has nothing usable slower than SF9. The firmware holds the same rule (src/lora_split.h).
export const loraSfProblem = (region, sf) => region === 'US915' && Number(sf) > 9
  ? 'LoRaWAN speed: in North America (US915) choose Automatic or SF7 to SF9.' : '';

const yesNo = { 1: 'Yes', 0: 'No' };
const use = { 0: 'Yes', 1: 'No' };   // the no_* settings are "off" switches
const sensor = (key, name, help) => [key, `Use ${name}`, help, use];
const reading = (key, name, help = '') => [key, `Publish ${name}`, help, use];

export const GROUPS = [
  { title: 'This sensor', fields: [
    ['country', 'Country', 'Readings are filed under your country and region.'],
    ['subdivision', 'State or region', ''],
    ['name_prefix', 'Name shared by your sensors', 'Your household or group, such as Smith. The sensor appears as Smith_office.'],
    ['location', 'Name of this sensor', 'Where this one is, such as office, garage or balcony. Different for each sensor.'],
    ['deployment', 'Where it is', 'Indoor and outdoor readings are kept apart.', { 1: 'Indoor', 2: 'Outdoor', 3: 'Mixed (e.g. covered deck)' }],
    ['node_info', 'Description (optional)', 'How it is mounted, up to 64 characters. Public, and helps people judge the data.'],
    ['node_info_url', 'Link about your setup (optional)', 'A page with more detail or photos.'],
  ] },
  { title: 'WiFi and server', fields: [
    ['wifi_ssid', 'WiFi network', '2.4 GHz only: ESP32 boards cannot see 5 GHz networks.'],
    ['wifi_password', 'WiFi password', 'Stored on the board.'],
    ['mqtt_server', 'MQTT server', 'Keep mqtt.wesense.earth to contribute to the public map, or enter your own station.'],
    ['mqtt_user', 'MQTT user', ''],
    ['mqtt_password', 'MQTT password', ''],
  ] },
  { title: 'Position', fields: [
    ['latitude', 'Latitude', 'Decimal degrees, such as -36.8485. Boards with GPS find their own position; leave 0 for those.'],
    ['longitude', 'Longitude', 'Decimal degrees, such as 174.7633.'],
    ['altitude', 'Altitude in metres', 'Height above sea level.'],
    ['gps_privacy', 'Published accuracy', 'How closely the public map shows where you are.', { 2: 'About 100 m', 1: 'About 1 km', 0: 'Exact' }],
  ] },
  { title: 'Firmware updates', fields: [
    ['update_mode', 'Update over WiFi', 'My sensors can switch between asking and daily as often as you like, with your owner key. Never can only be changed here, over USB. Releases must be signed with the WeSense key, so updating means trusting WeSense to publish firmware for your sensor.', { 1: 'Only when I ask', 2: 'Automatically, checked daily', 0: 'Never (only USB can turn updates back on)' }],
  ] },
  { title: 'LoRaWAN', fields: [
    ['lorawan_off', 'LoRaWAN', 'Long-range radio for places without WiFi. Needs a board with a LoRa radio.', { 1: 'Off', 0: 'On' }],
    ['lora_region', 'Radio region', 'The frequency plan where you are. It must match the law there.', { '': 'Not set', AU915: 'AU915 (Australia, New Zealand)', EU868: 'EU868 (Europe)', US915: 'US915 (North America)', AS923: 'AS923 (Asia)', IN865: 'IN865 (India)', KR920: 'KR920 (South Korea)', CN470: 'CN470 (China)' }],
    ['lora_sf', 'LoRaWAN speed', 'Automatic suits most places. A fixed speed is your choice to make: too fast and the gateway will not hear the sensor. In Australia and New Zealand, SF10 to SF12 work only if your network allows long transmissions.', { 0: 'Automatic', 7: 'SF7 (fastest, shortest range)', 8: 'SF8', 9: 'SF9', 10: 'SF10', 11: 'SF11', 12: 'SF12 (slowest, longest range)' }],
    ['app_eui', 'AppEUI / JoinEUI', '16 hex digits from your device in The Things Network console (MSB).'],
    ['dev_eui', 'DevEUI', '16 hex digits (MSB). Different for each sensor.'],
    ['app_key', 'AppKey', '32 hex digits (MSB).'],
  ] },
  { title: 'Sensors', advanced: true, intro: 'Connected sensors are found automatically. Change these only to ignore one that is connected, such as a faulty one.', fields: [
    sensor('no_sht4x', 'SHT4x', 'Temperature and humidity (high precision).'),
    ['sht4x_model', 'SHT4x model', 'Read from the sensor itself. Choose only if it is detected wrongly.', { '': 'Detect', SHT40: 'SHT40', SHT41: 'SHT41', SHT45: 'SHT45' }],
    sensor('no_tmp117', 'TMP117', 'Temperature only (±0.1 °C).'),
    sensor('no_aht20', 'AHT20', 'Temperature and humidity (backup).'),
    sensor('no_scd4x', 'SCD40 / SCD41', 'CO2.'),
    sensor('no_scd30', 'SCD30', 'CO2 (older model).'),
    sensor('no_cm1106', 'CM1106-C (I2C)', 'CO2.'),
    sensor('no_c8co2', 'CM1106-C (UART)', 'CO2, also sold as C8.'),
    sensor('no_sgp41', 'SGP41', 'VOC and NOx air quality.'),
    sensor('no_pms5003', 'PMS5003', 'Particulate matter PM1, PM2.5 and PM10.'),
    sensor('no_ms5611', 'MS5611', 'Air pressure (high precision).'),
    sensor('no_bmp390', 'BMP390', 'Air pressure.'),
    sensor('no_bmp5', 'BMP580 / BMP581 / BMP585', 'Air pressure.'),
    ['bmp5_model', 'BMP58x model', 'The BMP580 and BMP581 cannot be told apart by the board. Choose the one fitted.', { '': 'Not stated', BMP580: 'BMP580', BMP581: 'BMP581' }],
    sensor('no_bmp280', 'BMP280', 'Air pressure.'),
    sensor('no_bme680', 'BME680', 'Pressure and gas resistance.'),
    ['above_3000m', 'Above 3000 m altitude', 'A genuine MS5611 reads under 700 hPa up there.', yesNo],
    sensor('no_ina219', 'INA219', 'DC power monitor.'),
    sensor('no_ina226', 'INA226', 'DC power monitor.'),
    sensor('no_tsl2591', 'TSL2591', 'Light.'),
    sensor('no_ltr390', 'LTR-390UV', 'UV index.'),
    sensor('no_sps30', 'SPS30', 'Particulate matter PM1, PM2.5 and PM10.'),
    ['mic_clk', 'IM73D122 microphone clock pin', 'Noise level, on ESP32 and ESP32-S3 only. Only the level is sent, never sound. -1 means no microphone.'],
    ['mic_data', 'IM73D122 microphone data pin', '-1 means no microphone.'],
    sensor('no_gps', 'GPS', ''),
    sensor('no_pmu', 'power chip (T-Beam)', ''),
    sensor('no_display', 'OLED screen', ''),
  ] },
  { title: 'Individual readings', advanced: true, intro: 'Keep a sensor but drop one of its readings, for example when its temperature reads high. CO2 and pressure sensors often have a temperature reading that is only a side feature.', fields: [
    reading('no_sht4x_t', 'SHT4x temperature'), reading('no_sht4x_h', 'SHT4x humidity'),
    reading('no_tmp117_t', 'TMP117 temperature'),
    reading('no_aht20_t', 'AHT20 temperature'), reading('no_aht20_h', 'AHT20 humidity'),
    reading('no_scd4x_t', 'SCD4x temperature'), reading('no_scd4x_h', 'SCD4x humidity'),
    reading('no_scd30_t', 'SCD30 temperature', 'Off by default: it read 2 °C high in testing.'),
    reading('no_scd30_h', 'SCD30 humidity', 'Off by default: humidity reads low when the temperature reads high.'),
    reading('no_bme680_t', 'BME680 temperature'), reading('no_bme680_h', 'BME680 humidity'),
    reading('no_bmp280_t', 'BMP280 temperature'), reading('no_bmp390_t', 'BMP390 temperature'),
    reading('no_bmp5_t', 'BMP58x temperature'),
    reading('no_ms5611_t', 'MS5611 temperature', 'Off by default: it reports how warm the chip is, not the air.'),
    reading('no_cm1106_co2', 'CM1106-C (I2C) CO2'), reading('no_c8co2_co2', 'CM1106-C (UART) CO2'),
  ] },
  { title: 'Power and time', advanced: true, fields: [
    ['battery', 'Running on a battery', 'Reports the battery level. Leave off for USB-powered boards, which would report the charger instead.', yesNo],
    ['battery_pin', 'Battery sense pin', 'For your own wiring: the GPIO of a 2:1 divider across one lithium cell. -1 uses the board\'s own.'],
    ['deep_sleep', 'Deep sleep', 'For battery sensors: sleeps between readings. A WiFi sensor does not sleep with an SCD4x, CM1106-C, SGP41, PMS5003 or GPS, sends no gas readings, and stays awake for 10 minutes after a reset. Commands sent from My sensors while it sleeps are carried out when it next wakes, and automatic updates still happen daily. A LoRaWAN sensor sends no VOC, NOx or gas readings and takes no updates over WiFi.', yesNo],
    ['gps_time', 'Take the time from GPS', 'For sensors with no internet.', yesNo],
    ['gmt_offset', 'Time zone, seconds from UTC', '43200 is UTC+12. Stored data is always UTC.'],
    ['dst_offset', 'Daylight saving, seconds', '3600 while daylight saving applies, otherwise 0.'],
  ] },
  { title: 'Network details', advanced: true, fields: [
    ['mqtt_port', 'MQTT port', '8883 encrypted, 1883 unencrypted.'],
    ['mqtt_tls', 'Encrypt the MQTT connection', 'Works with servers that have a Let\'s Encrypt certificate.', yesNo],
    ['wifi_on', 'Use WiFi', '', yesNo],
    ['mqtt_on', 'Publish over MQTT', '', yesNo],
    ['wifi_time_only', 'Use WiFi only to set the clock', 'For LoRaWAN sensors that start within reach of WiFi.', yesNo],
  ] },
  { title: 'Remote access and your own update server', advanced: true, fields: [
    ['telnet_on', 'Serial monitor over the network', 'Listens on port 2323, only once a password is set.', yesNo],
    ['telnet_pass', 'Serial monitor password', ''],
    ['telnet_ip', 'Allow only this computer', 'An IP address. Empty allows any computer on your network.'],
    ['syslog_on', 'Send logs to a syslog server', '', yesNo],
    ['syslog_host', 'Syslog server IP address', ''],
    ['syslog_port', 'Syslog port', ''],
    ['update_own', 'Take updates from my own server', 'Instead of WeSense releases.', yesNo],
    ['update_url', 'Update folder address', 'Starts https:// and ends with /.'],
    ['owner_key', 'Owner’s public key', 'Filled in by “Own this board” below. Without one the board takes no commands.'],
    ['update_key', 'Your public signing key', 'From tools/release.py keygen --own.'],
    ['push_password', 'Push update password', 'Lets you send a build from your computer. Needs your signing key.'],
  ] },
];
