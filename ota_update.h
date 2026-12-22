// Over-the-air updates: push (ArduinoOTA, same network) and pull (HTTPS, told over MQTT).
// Both accept only firmware signed with your key. Use tools/ota.py; see OTA.md.
// Included by the sketch just before setup(), so it can use the sketch's globals.
#pragma once

#if !OTA_ENABLED

inline void otaBegin() {}
inline void otaLoop() {}
inline void otaRequest(const String&) {
  publishCommandResult("ERROR", "Updates are off: set OTA_ENABLED 1 in credentials.h", "system/update");
}

#else

#include <ArduinoOTA.h>
#include <HTTPClient.h>
#include <Update.h>
#include <SHA2Builder.h>
#include <WiFiClientSecure.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include "ca_cert.h"
#include "ota_manifest.h"
#include "ota_public_key.h"   // made by: tools/ota.py keygen

static_assert(ENABLE_WIFI && ENABLE_MQTT && !WIFI_STOP_AFTER_TIME_SYNC && !ENABLE_DEEP_SLEEP,
              "OTA_ENABLED needs WiFi and MQTT staying on, without deep sleep");
static_assert(!telnetPasswordUnusable(OTA_PASSWORD) && !telnetPasswordUnusable(OTA_HTTP_PASSWORD),
              "Set your own OTA_PASSWORD and OTA_HTTP_PASSWORD in credentials.h");

const uint32_t OTA_TRIAL_LIMIT_MS = 600000;   // new firmware has 10 min (setup() included) to prove itself
const uint32_t OTA_HEALTHY_FOR_MS = 60000;    // ...by holding MQTT for 1 min
const uint32_t OTA_STALL_MS = 30000;
const float OTA_MIN_BATTERY_V = 3.70f;
const uint32_t OTA_MAX_TRIES = 3;             // downloads of one update before giving up on it

// Stops the Arduino core from accepting new firmware before we have tested it.
extern "C" bool verifyRollbackLater() { return true; }

static bool otaOnTrial = false;
static esp_timer_handle_t otaTimer;
static char otaPending[600] = "";   // pull command waiting for loop()
static String otaReport;            // result waiting for MQTT
static String otaReportStatus;

static void otaSay(const char* status, const String& message) {
  Serial.println("OTA: " + message);
  otaReportStatus = status;
  otaReport = message;
}

static uint32_t otaSensorMask() {
  const bool present[] = {aht20Available, scd4xAvailable, scd30Available, cm1106cAvailable, sgp41Available,
                          bmp280Available, bmp390Available, ms5611Available, bme680Available, sht4xAvailable,
                          tmp117Available, pms5003Available, c8co2Available, ina219Available, pmuAvailable};
  uint32_t mask = 0;
  for (size_t i = 0; i < sizeof(present) / sizeof(present[0]); i++) mask |= (uint32_t)present[i] << i;
  return mask;
}

static bool otaBatteryOk() {
  if (!BATTERY_MONITORING) return true;
  float volts = 0;
  if (pmuAvailable) {
    volts = PMU.getBattVoltage() / 1000.0;
  } else if (batterySensePin >= 0) {
    uint32_t mv = 0;
    for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(batterySensePin);
    volts = mv / 16.0 / 1000.0 * g_boardConfig.battery_ratio;
  }
  return volts >= OTA_MIN_BATTERY_V;
}

// The new image is written and will boot next: remember enough to judge it, and refuse older ones.
static void otaRememberUpdate(uint32_t build) {
  Preferences prefs;
  prefs.begin("ota", false);
  if (build > 1700000000UL) prefs.putUInt("build", build);   // ignore an unsynchronised clock
  prefs.putUInt("old", esp_ota_get_running_partition()->address);
  prefs.putUInt("sensors", otaSensorMask());
  prefs.putBool("trial", true);
  prefs.end();
}

static UpdaterECDSAVerifier& otaVerifier() {
  static UpdaterECDSAVerifier verifier(OTA_PUBLIC_KEY, sizeof(OTA_PUBLIC_KEY), HASH_SHA256);
  return verifier;
}

// First thing in setup(): if this is an unproven image, start the clock. A restart while unproven
// (from here, a crash, the watchdog or a power cut) makes the bootloader go back to the old image.
void otaBegin() {
  client.setBufferSize(768);   // the pull command does not fit the default 256 bytes
  esp_ota_img_states_t state;
  otaOnTrial = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK
               && state == ESP_OTA_IMG_PENDING_VERIFY;
  if (!otaOnTrial) {
    Preferences prefs;
    prefs.begin("ota", false);
    if (prefs.getBool("trial", false) && prefs.getUInt("old", 0) == esp_ota_get_running_partition()->address) {
      otaSay("ERROR", "New firmware failed its trial: rolled back to the previous version");
      prefs.putBool("trial", false);
    }
    prefs.end();
    return;
  }
  Serial.println("OTA: new firmware on trial");
  esp_timer_create_args_t args = {};
  args.callback = [](void*) { esp_restart(); };
  args.name = "ota_trial";
  ESP_ERROR_CHECK(esp_timer_create(&args, &otaTimer));
  ESP_ERROR_CHECK(esp_timer_start_once(otaTimer, OTA_TRIAL_LIMIT_MS * 1000ULL));
}

// Healthy = MQTT stays connected and every sensor the old firmware found is still found.
static void otaCheckTrial() {
  static uint32_t healthySince = 0;
  Preferences prefs;
  static uint32_t before = 0;
  static bool loaded = false;
  if (!loaded) {
    prefs.begin("ota", true);
    before = prefs.getUInt("sensors", 0);
    prefs.end();
    loaded = true;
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
  prefs.end();
  otaSay("SUCCESS", "New firmware passed its trial and is now permanent");
}

static void otaPull(const char* payload) {
  OtaManifest m;
  if (!otaParseManifest(payload, m)) return otaSay("ERROR", "Malformed update command");

  SHA256Builder signedHash;
  signedHash.begin();
  signedHash.add((const uint8_t*)payload, m.signedLen);
  signedHash.calculate();
  if (!otaVerifier().verify(&signedHash, m.sig, m.sigLen)) return otaSay("ERROR", "Update command signature is wrong");

  const esp_partition_t* slot = esp_ota_get_next_update_partition(NULL);
  if (!slot) return otaSay("ERROR", "No second app slot: flash once by USB with a two-slot partition scheme");
  Preferences prefs;
  prefs.begin("ota", true);
  uint32_t lastBuild = prefs.getUInt("build", 0);
  prefs.end();
  const char* reason = otaRejectReason(m, deviceTopicPrefix, lastBuild, slot->size);
  if (reason) {
    // The command stays retained on the broker, so "already applied" is normal on every reconnect.
    Serial.printf("OTA: ignored, %s\n", reason);
    if (m.build != lastBuild) otaSay("ERROR", String("Update refused: ") + reason);
    return;
  }
  if (!otaBatteryOk()) return otaSay("ERROR", "Update refused: battery too low or unreadable");

  // The command is retained, so without a limit a broken download would repeat on every reconnect.
  prefs.begin("ota", false);
  uint32_t tries = prefs.getUInt("tried", 0) == m.build ? prefs.getUInt("tries", 0) : 0;
  if (tries < OTA_MAX_TRIES) {
    prefs.putUInt("tried", m.build);
    prefs.putUInt("tries", tries + 1);
  }
  prefs.end();
  if (tries >= OTA_MAX_TRIES) return;

  Serial.println("OTA: downloading");
  client.disconnect();   // free its TLS memory for the download
  WiFiClientSecure tls;
  tls.setCACert(ISRG_ROOT_X1_CA);
  HTTPClient http;
  http.setTimeout(OTA_STALL_MS);
  if (!http.begin(tls, m.url)) return otaSay("ERROR", "Bad update URL");
  http.setAuthorization(OTA_HTTP_USER, OTA_HTTP_PASSWORD);
  int code = http.GET();
  if (code != HTTP_CODE_OK || http.getSize() != (int)m.size) {
    http.end();
    return otaSay("ERROR", "Download failed: HTTP " + String(code) + " or wrong size");
  }

  if (!Update.installSignature(&otaVerifier()) || !Update.begin(m.size)) {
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
    return otaSay("ERROR", "Download incomplete or not the signed file; nothing changed");
  }
  if (!Update.end()) return otaSay("ERROR", String("Firmware rejected: ") + Update.errorString());
  otaRememberUpdate(m.build);
  Serial.println("OTA: written, restarting");
  delay(500);
  ESP.restart();
}

void otaRequest(const String& payload) {
  if (payload.length() >= sizeof(otaPending)) return otaSay("ERROR", "Update command too long");
  // Run from loop(), not from inside the MQTT callback; waits there while on trial.
  strcpy(otaPending, payload.c_str());
}

static void otaStartPush() {
  ArduinoOTA.setHostname(getSanitizedHostname().c_str());
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.setSignature(&otaVerifier());
  ArduinoOTA.onProgress([](unsigned int, unsigned int) { esp_task_wdt_reset(); });
  ArduinoOTA.onEnd([]() { otaRememberUpdate(time(nullptr)); });
  ArduinoOTA.onError([](ota_error_t e) { otaSay("ERROR", "Push update failed (" + String(e) + "); nothing changed"); });
  ArduinoOTA.begin();
}

void otaLoop() {
  static bool pushStarted = false;
  if (otaReport.length() && client.connected()) {
    publishCommandResult(otaReportStatus, otaReport, "system/update");
    otaReport = "";
  }
  if (otaOnTrial) return otaCheckTrial();   // never overwrite the only good image
  if (WiFi.status() != WL_CONNECTED) return;
  if (!pushStarted) {
    otaStartPush();
    pushStarted = true;
  }
  if (otaBatteryOk()) ArduinoOTA.handle();
  if (otaPending[0]) {
    otaPull(otaPending);
    otaPending[0] = 0;
  }
}

#endif  // OTA_ENABLED
