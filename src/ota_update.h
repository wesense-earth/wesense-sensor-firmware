// Over-the-air updates. The board fetches a signed list for its board type over HTTPS, from
// WeSense's releases or from your own server, and installs a newer signed image on trial.
// By default only when the owner asks (update_mode). Included by the sketch just before setup().
#pragma once

#include <ArduinoOTA.h>
#include <HTTPClient.h>
#include <SHA2Builder.h>
#include <Update.h>
#include <WiFiClientSecure.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include "ota_manifest.h"
#include "update_key.h"   // OFFICIAL_UPDATE_KEY, made by: tools/release.py keygen

const char* const OFFICIAL_UPDATE_URL = "https://github.com/wesense-earth/wesense-sensor-firmware/releases/latest/download/";
const uint32_t OTA_TRIAL_LIMIT_MS = 600000;   // new firmware has 10 min (setup() included) to prove itself
const uint32_t OTA_HEALTHY_FOR_MS = 60000;    // ...by holding MQTT for 1 min
const uint32_t OTA_STALL_MS = 30000;
const uint32_t OTA_FIRST_CHECK_MS = 300000;
const uint32_t OTA_CHECK_EVERY_MS = 86400000;
const uint32_t OTA_MAX_TRIES = 3;             // downloads of one release before giving up on it

// Stops the Arduino core from accepting new firmware before we have tested it.
extern "C" bool verifyRollbackLater() { return true; }

static bool otaOnTrial = false;
static esp_timer_handle_t otaTimer;
static bool otaCheckWanted = false;
RTC_DATA_ATTR uint32_t rtc_updateCheckedAt = 0;   // survives deep sleep
static String otaReport;                      // result waiting for MQTT
static String otaReportStatus;

static void otaSay(const char* status, const String& message) {
  Serial.println("Update: " + message);
  otaReportStatus = status;
  otaReport = message;
}

// Trials need the network to stay up, so LoRaWAN-only boards do not update. A sleeping WiFi board
// does so while it is awake.
static bool otaPossible() {
  return ENABLE_WIFI && ENABLE_MQTT && !WIFI_STOP_AFTER_TIME_SYNC;
}

// In the order of otaSensorMask's bits.
static const char* const OTA_SENSOR_NAMES[] = {"aht20", "scd4x", "scd30", "cm1106", "sgp41", "bmp280", "bmp390",
                                               "ms5611", "bme680", "sht4x", "tmp117", "pms5003", "c8co2",
                                               "ina219", "pmu",
                                               "bmp5", "ina226", "tsl2591", "ltr390", "sps30"};

static uint32_t otaSensorMask() {
  const bool present[] = {aht20Available, scd4xAvailable, scd30Available, cm1106cAvailable, sgp41Available,
                          bmp280Available, bmp390Available, ms5611Available, bme680Available, sht4xAvailable,
                          tmp117Available, pms5003Available, c8co2Available, ina219Available, pmuAvailable,
                          bmp5Available, ina226Available, tsl2591Available, ltr390Available, sps30Available};
  uint32_t mask = 0;
  for (size_t i = 0; i < sizeof(present) / sizeof(present[0]); i++) mask |= (uint32_t)present[i] << i;
  return mask;
}

static bool otaBatteryOk() {
  if (!BATTERY_MONITORING) return true;
  float volts = 0;
  if (pmuAvailable) {
    volts = axp.getBattVoltage() / 1000.0;
  } else if (batterySensePin >= 0) {
    uint32_t mv = 0;
    for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(batterySensePin);
    volts = mv / 16.0 / 1000.0 * g_boardConfig.battery_ratio;
  }
  return batteryAllowsUpdate(volts);
}

static const char* otaResetName(int reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "power cycle";
    case ESP_RST_SW: return "restart by the firmware";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout (power dipped)";
    default: return "";
  }
}

// The last trial that did not pass, or "" if none. The trial image keeps the record as it goes, so
// it survives whatever stops it.
static String otaLastFailure() {
  Preferences prefs;
  prefs.begin("ota", true);
  String story;
  if (prefs.isKey("t_up")) {
    String missing;
    uint32_t mask = prefs.getUInt("t_miss", 0);
    for (size_t i = 0; i < sizeof(OTA_SENSOR_NAMES) / sizeof(OTA_SENSOR_NAMES[0]); i++)
      if (mask & (1u << i)) missing += String(missing.length() ? " " : "") + OTA_SENSOR_NAMES[i];
    char text[200];
    otaTrialStory(text, sizeof(text), prefs.getUInt("t_up", 0), prefs.getBool("t_mqtt", false),
                  missing.c_str(), otaResetName(prefs.getInt("t_end", 0)));
    story = "build " + String(prefs.getUInt("build", 0)) + ": " + text;
  }
  prefs.end();
  return story;
}

// The new image is written and will boot next: remember enough to judge it.
static void otaRememberUpdate(uint32_t build) {
  Preferences prefs;
  prefs.begin("ota", false);
  prefs.putUInt("build", build);
  prefs.putUInt("old", esp_ota_get_running_partition()->address);
  prefs.putUInt("sensors", otaSensorMask());
  prefs.putBool("trial", true);
  prefs.end();
}

// First thing in setup(): if this is an unproven image, start the clock. A restart while unproven
// (from here, a crash, the watchdog or a power cut) makes the bootloader go back to the old image.
void otaBegin() {
  esp_ota_img_states_t state;
  otaOnTrial = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK
               && state == ESP_OTA_IMG_PENDING_VERIFY;
  if (!otaOnTrial) {
    Preferences prefs;
    prefs.begin("ota", false);
    if (prefs.getBool("trial", false) && prefs.getUInt("old", 0) == esp_ota_get_running_partition()->address) {
      prefs.putUInt("failed", prefs.getUInt("build", 0));
      prefs.putBool("trial", false);
      prefs.putInt("t_end", esp_reset_reason());   // this boot is the one that ended the trial
      prefs.end();
      String why = otaLastFailure();
      otaSay("ERROR", "New firmware failed its trial: rolled back to the previous version" +
                      (why.length() ? " (" + why + ")" : String()));
      return;
    }
    prefs.end();
    return;
  }
  Serial.println("Update: new firmware on trial");
  Preferences prefs;
  prefs.begin("ota", false);
  prefs.putUInt("t_up", 0);
  prefs.putBool("t_mqtt", false);
  prefs.putUInt("t_miss", 0);
  prefs.remove("t_end");
  prefs.end();
  esp_timer_create_args_t args = {};
  args.callback = [](void*) { esp_restart(); };
  args.name = "ota_trial";
  ESP_ERROR_CHECK(esp_timer_create(&args, &otaTimer));
  ESP_ERROR_CHECK(esp_timer_start_once(otaTimer, OTA_TRIAL_LIMIT_MS * 1000ULL));
}

// Healthy = MQTT stays connected and every sensor the old firmware found is still found.
static void otaCheckTrial() {
  static uint32_t healthySince = 0;
  static uint32_t before = 0;
  static bool loaded = false;
  Preferences prefs;
  if (!loaded) {
    prefs.begin("ota", true);
    before = prefs.getUInt("sensors", 0);
    prefs.end();
    loaded = true;
  }
  static uint32_t noted = 0;
  if (millis() - noted >= 5000) {   // only changed values are written to flash
    noted = millis();
    prefs.begin("ota", false);
    prefs.putUInt("t_up", millis() / 1000);
    if (client.connected()) prefs.putBool("t_mqtt", true);
    prefs.putUInt("t_miss", before & ~otaSensorMask());
    prefs.end();
  }
  if (!client.connected() || (otaSensorMask() & before) != before) {
    healthySince = 0;
    return;
  }
  if (!healthySince) healthySince = millis();
  if (millis() - healthySince < OTA_HEALTHY_FOR_MS) return;
  ESP_ERROR_CHECK(esp_ota_mark_app_valid_cancel_rollback());
  otaOnTrial = false;
  esp_timer_stop(otaTimer);
  prefs.begin("ota", false);
  prefs.putBool("trial", false);
  prefs.remove("t_up");   // no failure to remember
  prefs.end();
  otaSay("SUCCESS", "New firmware " FW_VERSION " passed its trial and is now permanent");
}

static bool otaKeySet() {
  for (size_t i = 0; i < sizeof(update_key); i++)
    if (update_key[i]) return true;
  return false;
}

// The certificate authorities built into the ESP-IDF libraries.
extern const uint8_t caBundle[] asm("_binary_x509_crt_bundle_start");
extern const uint8_t caBundleEnd[] asm("_binary_x509_crt_bundle_end");

// A TLS connection checked against that bundle. The core's stop() forgets to attach the bundle but
// still expects it, and HTTPClient calls stop() before connecting and on a redirect, so attach it
// at each connect.
class OtaTls : public WiFiClientSecure {
 public:
  int connect(const char* host, uint16_t port, int32_t timeout) override {
    setCACertBundle(caBundle, caBundleEnd - caBundle);
    return WiFiClientSecure::connect(host, port, timeout);
  }
};

// Opens url for reading. GitHub redirects release downloads, so follow redirects.
static int otaGet(HTTPClient& http, OtaTls& tls, const String& url) {
  http.setTimeout(OTA_STALL_MS);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (!http.begin(tls, url)) return -1;
  return http.GET();
}

// Why a request failed. HTTPClient only says -1 for any connection or certificate problem.
static String otaWhy(WiFiClientSecure& tls, int code) {
  char text[100] = "none";
  int err = tls.lastError(text, sizeof(text));
  IPAddress ip;
  return "HTTP " + String(code) + ", TLS " + String(err) + " " + text +
         ", github.com " + (WiFi.hostByName("github.com", ip) ? "resolves" : "does not resolve") +
         ", free " + String(ESP.getFreeHeap()) + " largest " + String(ESP.getMaxAllocHeap());
}

// asked: someone sent the command, so say what happened even when there is nothing to do.
static void otaCheck(bool asked) {
  const char* base = update_own ? update_url : OFFICIAL_UPDATE_URL;
  const uint8_t* key = update_own ? update_key : OFFICIAL_UPDATE_KEY;
  size_t keyLen = update_own ? sizeof(update_key) : sizeof(OFFICIAL_UPDATE_KEY);
  if (update_own && (!otaKeySet() || strncmp(base, "https://", 8) != 0 || base[strlen(base) - 1] != '/'))
    return otaSay("ERROR", "update_own needs update_key and an https:// update_url ending in /");

  Serial.println("Update: checking");
  client.disconnect();   // free its TLS memory; loop() reconnects

  String list;
  {
    OtaTls tls;
    HTTPClient http;
    int code = otaGet(http, tls, String(base) + "manifest-" FW_BOARD ".txt");
    if (code != HTTP_CODE_OK || http.getSize() > 600) {
      String why = otaWhy(tls, code);
      http.end();
      return otaSay("ERROR", "Could not read the release list: " + why);
    }
    list = http.getString();
    http.end();
  }
  list.trim();

  OtaManifest m;
  if (!otaParseManifest(list.c_str(), m)) return otaSay("ERROR", "The release list is malformed");
  UpdaterECDSAVerifier verifier(key, keyLen, HASH_SHA256);
  SHA256Builder signedHash;
  signedHash.begin();
  signedHash.add((const uint8_t*)list.c_str(), m.signedLen);
  signedHash.calculate();
  if (!verifier.verify(&signedHash, m.sig, m.sigLen)) return otaSay("ERROR", "The release list's signature is wrong");

  const esp_partition_t* slot = esp_ota_get_next_update_partition(NULL);
  if (!slot) return otaSay("ERROR", "No second app slot: flash once by USB");
  Preferences prefs;
  prefs.begin("ota", true);
  uint32_t failed = prefs.getUInt("failed", 0);
  uint32_t tries = prefs.getUInt("tried", 0) == m.build ? prefs.getUInt("tries", 0) : 0;
  prefs.end();
  const char* reason = otaRejectReason(m, FW_BOARD, FW_BUILD, failed, slot->size);
  if (!reason && tries >= OTA_MAX_TRIES) reason = "it failed to download three times";
  if (reason) {
    Serial.printf("Update: not installing, %s\n", reason);
    if (asked) otaSay("INFO", String("Not installing: ") + reason);
    return;
  }
  if (!otaBatteryOk()) return otaSay("ERROR", "Not installing: battery too low");

  prefs.begin("ota", false);
  prefs.putUInt("tried", m.build);
  prefs.putUInt("tries", tries + 1);
  prefs.end();

  // Say so before going quiet. MQTT is dropped again to leave memory for the download.
  if (client.connect(mqttClientID, mqtt_user, mqtt_password))
    publishCommandResult("INFO", "Installing build " + String(m.build) + " over " FW_VERSION, "system/update");
  client.disconnect();

  Serial.println("Update: downloading");
  OtaTls tls;
  HTTPClient http;
  int code = otaGet(http, tls, String(base) + m.file);
  if (code != HTTP_CODE_OK || http.getSize() != (int)m.size) {
    String why = code == HTTP_CODE_OK ? "wrong size" : otaWhy(tls, code);
    http.end();
    return otaSay("ERROR", "Download failed: " + why);
  }
  if (!Update.installSignature(&verifier) || !Update.begin(m.size)) {
    http.end();
    return otaSay("ERROR", String("Cannot start update: ") + Update.errorString());
  }
  SHA256Builder imageHash;
  imageHash.begin();
  WiFiClient* stream = http.getStreamPtr();
  uint8_t buf[1024];
  uint32_t done = 0, lastData = millis();
  while (done < m.size && millis() - lastData < OTA_STALL_MS) {
    esp_task_wdt_reset();
    size_t ready = stream->available();
    if (!ready) {
      if (!http.connected()) break;
      delay(10);
      continue;
    }
    int n = stream->readBytes(buf, min(min(ready, sizeof(buf)), (size_t)(m.size - done)));
    if (n <= 0 || Update.write(buf, n) != (size_t)n) break;
    imageHash.add(buf, n);
    done += n;
    lastData = millis();
  }
  http.end();
  imageHash.calculate();
  uint8_t digest[32];
  imageHash.getBytes(digest);
  if (done != m.size || memcmp(digest, m.sha256, sizeof(digest)) != 0) {
    Update.abort();
    return otaSay("ERROR", "Download incomplete or not the listed file; nothing changed");
  }
  if (!Update.end()) return otaSay("ERROR", String("Firmware rejected: ") + Update.errorString());
  otaRememberUpdate(m.build);
  Serial.println("Update: written, restarting");
  delay(500);
  ESP.restart();
}

// The owner's signed command system/update: "look for a new release now".
void otaRequest(const String&) {
  if (update_mode == 0) return otaSay("ERROR", "Updates are off on this board (update_mode=0)");
  if (!otaPossible()) return otaSay("ERROR", "Updates need WiFi and MQTT on");
  otaCheckWanted = true;   // run from loop(), not from inside the MQTT callback
  otaSay("INFO", "Looking for a newer release. Ask for the status in a few minutes to see the version.");
}

// Daily or manual updates. Saved and applied at once. Turning updates on at all takes the USB cable.
void handleSystemUpdateMode(const String& payload) {
  const char* value = updateModeSetting(payload.c_str());
  if (!value) {
    publishCommandResult("ERROR", "Send daily or manual", "system/update_mode");
  } else if (update_mode == 0) {
    publishCommandResult("ERROR", "Updates are off on this board: turn them on in the Flasher, over USB", "system/update_mode");
  } else if (update_mode == value[0] - '0') {
    publishCommandResult("SUCCESS", "Updates are already " + payload, "system/update_mode");
  } else if (!settingsSave("update_mode", value)) {
    publishCommandResult("ERROR", "Could not write to flash", "system/update_mode");
  } else {
    update_mode = value[0] - '0';
    publishCommandResult("SUCCESS", "Updates are now " + payload, "system/update_mode");
  }
}

// An answer is queued and will be published from loop().
bool otaPending() { return otaReport.length() > 0; }

// For developers: push a build over the local network, signed with your own key (tools/release.py push).
static void otaStartPush() {
  static UpdaterECDSAVerifier verifier(update_key, sizeof(update_key), HASH_SHA256);
  ArduinoOTA.setHostname(getSanitizedHostname().c_str());
  ArduinoOTA.setPassword(push_password);
  ArduinoOTA.setSignature(&verifier);
  ArduinoOTA.onProgress([](unsigned int, unsigned int) { esp_task_wdt_reset(); });
  ArduinoOTA.onEnd([]() { otaRememberUpdate(0); });
  ArduinoOTA.onError([](ota_error_t e) { otaSay("ERROR", "Push update failed (" + String(e) + "); nothing changed"); });
  ArduinoOTA.begin();
}

void otaLoop() {
  static bool pushStarted = false;
  static uint32_t lastCheck = 0;
  static bool checked = false;
  if (otaReport.length() && client.connected() &&
      publishCommandResult(otaReportStatus, otaReport, "system/update"))
    otaReport = "";
  if (otaOnTrial) return otaCheckTrial();   // never overwrite the only good image
  if (!otaPossible() || WiFi.status() != WL_CONNECTED) return;

  if (push_password[0] && otaKeySet()) {
    if (!pushStarted) {
      otaStartPush();
      pushStarted = true;
    }
    if (otaBatteryOk()) ArduinoOTA.handle();
  }

  // A node woken from sleep is never up long enough for millis(), so it goes by the clock
  bool dailyOnWake = isWakeFromDeepSleep() && client.connected() &&
                     getCurrentUnixTime() - rtc_updateCheckedAt >= OTA_CHECK_EVERY_MS / 1000;
  bool due = update_mode == 2 &&
             (dailyOnWake || millis() - lastCheck >= (checked ? OTA_CHECK_EVERY_MS : OTA_FIRST_CHECK_MS));
  if (otaCheckWanted || due) {
    bool asked = otaCheckWanted;
    otaCheckWanted = false;
    checked = true;
    lastCheck = millis();
    rtc_updateCheckedAt = getCurrentUnixTime();
    otaCheck(asked);
  }
}
