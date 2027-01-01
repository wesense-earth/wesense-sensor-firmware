// The board's settings: the variables the sketch uses, their factory values, and the table that
// lets them be read and changed over USB. To add a setting, add a variable and a table line.
#pragma once
#include <Preferences.h>
#include "settings.h"

// Identity
char COUNTRY_CODE[3] = "";             // ISO 3166-1, lowercase: nz, au, gb
char SUBDIVISION_CODE[4] = "";         // ISO 3166-2, lowercase: auk, vic
char NODE_NAME_PREFIX[25] = "";
char DEVICE_LOCATION[25] = "";
int DEPLOYMENT_TYPE = 1;               // 1 indoor, 2 outdoor, 3 mixed
char NODE_INFO[65] = "";
char NODE_INFO_URL[97] = "";

// Connections
bool ENABLE_WIFI = true;
bool ENABLE_MQTT = true;
bool DISABLE_LORAWAN = true;
bool WIFI_STOP_AFTER_TIME_SYNC = false;
char wifi_ssid[33] = "";
char wifi_password[65] = "";
char mqtt_server[65] = "mqtt.wesense.earth";
int mqtt_port = 8883;
char mqtt_user[65] = "";
char mqtt_password[65] = "";
bool mqtt_tls = true;

// LoRaWAN
char LORA_REGION[6] = "";              // AU915, EU868, US915, AS923, IN865, KR920 or CN470
int lora_sf = 0;                       // LoRaWAN speed: 0 automatic, or a fixed SF7 to SF12
uint8_t USER_APPEUI[8] = {0};
uint8_t USER_DEVEUI[8] = {0};
uint8_t USER_APPKEY[16] = {0};

// Location and time
float FIXED_LATITUDE = 0;
float FIXED_LONGITUDE = 0;
float FIXED_ALTITUDE = 0;
int gps_privacy = 2;                   // 0 exact, 1 about 1 km, 2 about 100 m (GpsPrivacyMode)
bool PREFER_GPS_TIME = false;
int gmt_offset_sec = 0;
int daylight_offset_sec = 0;

// Power
bool ENABLE_DEEP_SLEEP = false;
bool BATTERY_MONITORING = false;
int BATTERY_ADC_PIN = -1;

// Sensors and hardware
bool DISABLE_TMP117 = false, DISABLE_SHT4X = false, DISABLE_AHT20 = false, DISABLE_SCD4X = false,
     DISABLE_SCD30 = false, DISABLE_CM1106C = false, DISABLE_C8_CO2 = false, DISABLE_SGP41 = false,
     DISABLE_BMP280 = false, DISABLE_BMP390 = false, DISABLE_MS5611 = false, DISABLE_BME680 = false,
     DISABLE_PMS5003 = false, DISABLE_INA219 = false, DISABLE_GPS = false, DISABLE_PMU = false,
     DISABLE_DISPLAY = false;
bool DISABLE_BMP5 = false, DISABLE_INA226 = false, DISABLE_TSL2591 = false, DISABLE_LTR390 = false,
     DISABLE_SPS30 = false, DISABLE_BMP5_TEMPERATURE = false;
char BMP5_MODEL[7] = "";               // BMP580 or BMP581: the chip cannot say which it is
int MIC_CLK_PIN = -1, MIC_DATA_PIN = -1;  // IM73D122 microphone; ESP32 and ESP32-S3 only
bool DISABLE_TMP117_TEMPERATURE = false, DISABLE_SHT4X_TEMPERATURE = false, DISABLE_SHT4X_HUMIDITY = false,
     DISABLE_AHT20_TEMPERATURE = false, DISABLE_AHT20_HUMIDITY = false, DISABLE_SCD4X_TEMPERATURE = false,
     DISABLE_SCD4X_HUMIDITY = false,
     DISABLE_SCD30_TEMPERATURE = true,   // read 2 C high in testing
     DISABLE_SCD30_HUMIDITY = true,      // reads low when its temperature reads high
     DISABLE_BME680_TEMPERATURE = false, DISABLE_BME680_HUMIDITY = false, DISABLE_BMP280_TEMPERATURE = false,
     DISABLE_BMP390_TEMPERATURE = false, DISABLE_MS5611_TEMPERATURE = true, DISABLE_CM1106C_CO2 = false,
     DISABLE_C8_CO2_CO2 = false;
bool NODE_ABOVE_3000M = false;
bool FORCE_TBEAM_T3_S3_V12 = false;
bool BOARD_IS_BEETLE_C6 = false;
bool FORCE_RAK3312 = false;
bool BOARD_IS_SOLAR_NODE = false;       // WeSense solar node: its own battery curve
char SHT4X_FORCE[6] = "";              // empty: read the model from the sensor's serial number

// Remote access
bool ENABLE_SECURE_TELNET = true;      // only starts once telnet_pass is set
char TELNET_PASSWORD[65] = "";
char ALLOWED_TELNET_IP[46] = "";
bool ENABLE_SYSLOG = false;
char SYSLOG_SERVER[65] = "";
int SYSLOG_PORT = 514;

// Firmware updates (see ota_update.h)
int update_mode = 1;                   // 0 off (only USB changes it), 1 when the owner asks, 2 daily
bool update_own = false;               // false: WeSense releases; true: your server and key
char update_url[129] = "";
uint8_t update_key[91] = {0};          // your public key, DER
uint8_t owner_key[32] = {0};           // the public half of the owner key; without one, no commands
char push_password[65] = "";           // developers: push over the local network

#define S_TEXT(k, v)   {k, SET_TEXT, v, sizeof(v), 0, 0}
#define S_NAME(k, v)   {k, SET_NAME, v, sizeof(v), 0, 0}
#define S_CODE(k, v)   {k, SET_CODE, v, sizeof(v), 0, 0}
#define S_SECRET(k, v) {k, SET_SECRET, v, sizeof(v), 0, 0}
#define S_HEX(k, v)    {k, SET_HEX, v, sizeof(v), 0, 0}
#define S_BOOL(k, v)   {k, SET_BOOL, &v, sizeof(v), 0, 0}
#define S_INT(k, v, lo, hi)   {k, SET_INT, &v, sizeof(v), lo, hi}
#define S_FLOAT(k, v, lo, hi) {k, SET_FLOAT, &v, sizeof(v), lo, hi}

static const Setting SETTINGS[] = {
  S_CODE("country", COUNTRY_CODE), S_CODE("subdivision", SUBDIVISION_CODE),
  S_NAME("name_prefix", NODE_NAME_PREFIX), S_NAME("location", DEVICE_LOCATION),
  S_INT("deployment", DEPLOYMENT_TYPE, 1, 3), S_TEXT("node_info", NODE_INFO), S_TEXT("node_info_url", NODE_INFO_URL),
  S_BOOL("wifi_on", ENABLE_WIFI), S_BOOL("mqtt_on", ENABLE_MQTT), S_BOOL("lorawan_off", DISABLE_LORAWAN),
  S_BOOL("wifi_time_only", WIFI_STOP_AFTER_TIME_SYNC),
  S_TEXT("wifi_ssid", wifi_ssid), S_SECRET("wifi_password", wifi_password),
  S_TEXT("mqtt_server", mqtt_server), S_INT("mqtt_port", mqtt_port, 1, 65535),
  S_TEXT("mqtt_user", mqtt_user), S_SECRET("mqtt_password", mqtt_password), S_BOOL("mqtt_tls", mqtt_tls),
  S_TEXT("lora_region", LORA_REGION), S_INT("lora_sf", lora_sf, 0, 12), S_HEX("app_eui", USER_APPEUI), S_HEX("dev_eui", USER_DEVEUI),
  S_HEX("app_key", USER_APPKEY),
  S_FLOAT("latitude", FIXED_LATITUDE, -90, 90), S_FLOAT("longitude", FIXED_LONGITUDE, -180, 180),
  S_FLOAT("altitude", FIXED_ALTITUDE, -500, 9000), S_INT("gps_privacy", gps_privacy, 0, 2),
  S_BOOL("gps_time", PREFER_GPS_TIME), S_INT("gmt_offset", gmt_offset_sec, -43200, 50400),
  S_INT("dst_offset", daylight_offset_sec, 0, 7200),
  S_BOOL("deep_sleep", ENABLE_DEEP_SLEEP), S_BOOL("battery", BATTERY_MONITORING),
  S_INT("battery_pin", BATTERY_ADC_PIN, -1, 48),
  S_BOOL("no_tmp117", DISABLE_TMP117), S_BOOL("no_sht4x", DISABLE_SHT4X), S_BOOL("no_aht20", DISABLE_AHT20),
  S_BOOL("no_scd4x", DISABLE_SCD4X), S_BOOL("no_scd30", DISABLE_SCD30), S_BOOL("no_cm1106", DISABLE_CM1106C),
  S_BOOL("no_c8co2", DISABLE_C8_CO2), S_BOOL("no_sgp41", DISABLE_SGP41), S_BOOL("no_bmp280", DISABLE_BMP280),
  S_BOOL("no_bmp390", DISABLE_BMP390), S_BOOL("no_ms5611", DISABLE_MS5611), S_BOOL("no_bme680", DISABLE_BME680),
  S_BOOL("no_pms5003", DISABLE_PMS5003), S_BOOL("no_ina219", DISABLE_INA219), S_BOOL("no_gps", DISABLE_GPS),
  S_BOOL("no_pmu", DISABLE_PMU), S_BOOL("no_display", DISABLE_DISPLAY),
  S_BOOL("no_tmp117_t", DISABLE_TMP117_TEMPERATURE), S_BOOL("no_sht4x_t", DISABLE_SHT4X_TEMPERATURE),
  S_BOOL("no_sht4x_h", DISABLE_SHT4X_HUMIDITY), S_BOOL("no_aht20_t", DISABLE_AHT20_TEMPERATURE),
  S_BOOL("no_aht20_h", DISABLE_AHT20_HUMIDITY), S_BOOL("no_scd4x_t", DISABLE_SCD4X_TEMPERATURE),
  S_BOOL("no_scd4x_h", DISABLE_SCD4X_HUMIDITY), S_BOOL("no_scd30_t", DISABLE_SCD30_TEMPERATURE),
  S_BOOL("no_scd30_h", DISABLE_SCD30_HUMIDITY), S_BOOL("no_bme680_t", DISABLE_BME680_TEMPERATURE),
  S_BOOL("no_bme680_h", DISABLE_BME680_HUMIDITY), S_BOOL("no_bmp280_t", DISABLE_BMP280_TEMPERATURE),
  S_BOOL("no_bmp390_t", DISABLE_BMP390_TEMPERATURE), S_BOOL("no_ms5611_t", DISABLE_MS5611_TEMPERATURE),
  S_BOOL("no_cm1106_co2", DISABLE_CM1106C_CO2), S_BOOL("no_c8co2_co2", DISABLE_C8_CO2_CO2),
  S_BOOL("above_3000m", NODE_ABOVE_3000M), S_BOOL("tbeam_t3s3", FORCE_TBEAM_T3_S3_V12), S_BOOL("beetle_c6", BOARD_IS_BEETLE_C6), S_BOOL("solar_node", BOARD_IS_SOLAR_NODE),
  S_BOOL("rak3312", FORCE_RAK3312),
  S_TEXT("sht4x_model", SHT4X_FORCE),
  S_BOOL("no_bmp5", DISABLE_BMP5), S_BOOL("no_bmp5_t", DISABLE_BMP5_TEMPERATURE), S_TEXT("bmp5_model", BMP5_MODEL),
  S_BOOL("no_ina226", DISABLE_INA226), S_BOOL("no_tsl2591", DISABLE_TSL2591), S_BOOL("no_ltr390", DISABLE_LTR390),
  S_BOOL("no_sps30", DISABLE_SPS30), S_INT("mic_clk", MIC_CLK_PIN, -1, 48), S_INT("mic_data", MIC_DATA_PIN, -1, 48),
  S_BOOL("telnet_on", ENABLE_SECURE_TELNET), S_SECRET("telnet_pass", TELNET_PASSWORD),
  S_TEXT("telnet_ip", ALLOWED_TELNET_IP), S_BOOL("syslog_on", ENABLE_SYSLOG), S_TEXT("syslog_host", SYSLOG_SERVER),
  S_INT("syslog_port", SYSLOG_PORT, 1, 65535),
  S_INT("update_mode", update_mode, 0, 2), S_BOOL("update_own", update_own), S_TEXT("update_url", update_url),
  S_HEX("update_key", update_key), S_HEX("owner_key", owner_key), S_SECRET("push_password", push_password),
};
const size_t SETTINGS_COUNT = sizeof(SETTINGS) / sizeof(SETTINGS[0]);

static void settingsLoad() {
  Preferences prefs;
  if (!prefs.begin("cfg", true)) return;   // nothing saved yet
  for (size_t i = 0; i < SETTINGS_COUNT; i++) {
    if (!prefs.isKey(SETTINGS[i].key)) continue;
    const char* why = settingParse(SETTINGS[i], prefs.getString(SETTINGS[i].key, "").c_str());
    if (why) Serial.printf("cfg error stored %s: %s\n", SETTINGS[i].key, why);
  }
  prefs.end();
}

// The first setting still needed before the board can do its job, or NULL.
static const char* settingsMissing() {
  if (!COUNTRY_CODE[0]) return "country";
  if (!SUBDIVISION_CODE[0]) return "subdivision";
  if (!DEVICE_LOCATION[0]) return "location";
  if (ENABLE_WIFI && !wifi_ssid[0]) return "wifi_ssid";
  if (ENABLE_WIFI && ENABLE_MQTT && !mqtt_server[0]) return "mqtt_server";
  if (!DISABLE_LORAWAN && !LORA_REGION[0]) return "lora_region";
  return NULL;
}

static bool settingsSave(const char* key, const char* text) {
  Preferences prefs;
  if (!prefs.begin("cfg", false)) return false;
  bool ok = prefs.putString(key, text) == strlen(text);
  prefs.end();
  return ok;
}

static void settingsSerial() {
  static char line[256];
  static size_t n = 0;
  static const SettingsStore store = {
    settingsSave,
    []() { Preferences p; p.begin("cfg", false); p.clear(); p.end(); },
    []() { Serial.flush(); delay(200); ESP.restart(); },
    [](const char* reply) { Serial.println(reply); },
  };
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[n] = 0;
      if (!strcmp(line, "wesense get")) Serial.printf("cfg info board=%s version=%s id=%012llx\n", FW_BOARD, FW_VERSION, ESP.getEfuseMac());
      if (n) settingsCommand(line, SETTINGS, SETTINGS_COUNT, store);
      n = 0;
    } else if (n < sizeof(line) - 1) {
      line[n++] = c;
    }
  }
}

// Holds a board that is not set up yet. Returns only once nothing is missing (after a reboot).
static void settingsWaitUntilComplete() {
  const char* missing = settingsMissing();
  uint32_t said = 0;
  while (missing) {
    if (!said || millis() - said > 5000) {
      Serial.printf("cfg need %s - set this board up over USB (web flasher, or: wesense set %s=...)\n", missing, missing);
      said = millis();
    }
    settingsSerial();
    delay(20);
  }
}
