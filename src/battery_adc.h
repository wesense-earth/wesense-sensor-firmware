// Charge estimate for a single lithium cell from its voltage.
#pragma once
#include <stdint.h>
#include <string.h>

// Below this the pin is not reading a cell (unconnected, no battery or wrong pin).
const float BATTERY_MIN_PRESENT_V = 2.0f;

// A flat cell cannot carry a start-up: the board browns out and restarts before the charger can
// gain on it. Below STOP the board sleeps; once it has stopped it waits for RESUME.
const float BATTERY_STOP_V = 3.40f;
const float BATTERY_RESUME_V = 3.60f;
const uint32_t BATTERY_WAIT_SECONDS = 300;

// Charge needed to install an update without browning out part way.
const float OTA_MIN_BATTERY_V = 3.70f;

// A pin reading under BATTERY_MIN_PRESENT_V is not a cell the board is running from.
inline bool batteryAllowsUpdate(float volts) {
  return volts < BATTERY_MIN_PRESENT_V || volts >= OTA_MIN_BATTERY_V;
}

// The "battery" setting for a system/power command, or NULL if the payload is not one.
inline const char* powerSetting(const char* payload) {
  if (!strcmp(payload, "battery")) return "1";
  if (!strcmp(payload, "mains")) return "0";
  return 0;
}

inline bool batteryMustWait(float volts, bool recovering) {
  return volts >= BATTERY_MIN_PRESENT_V && volts < (recovering ? BATTERY_RESUME_V : BATTERY_STOP_V);
}

// The WeSense solar node curve was measured by running its AliExpress 1000 mAh LiPo flat at about
// 45 mA, with 0% at BATTERY_STOP_V. Every other board gets a generic resting-voltage table.
// shortcut: reads high while charging and low under load; use a fuel gauge if that matters.
inline float batteryPercentFromVolts(float volts, bool solarNode) {
  static const float GENERIC_V[] = {3.30f, 3.61f, 3.69f, 3.73f, 3.77f, 3.79f, 3.82f, 3.87f, 3.92f, 3.98f, 4.06f, 4.20f};
  static const float GENERIC_P[] = {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
  static const float SOLAR_V[] = {3.40f, 3.56f, 3.74f, 3.83f, 3.87f, 3.89f, 3.97f, 4.03f, 4.15f};
  static const float SOLAR_P[] = {0, 10, 20, 30, 40, 50, 60, 80, 100};
  const float* V = solarNode ? SOLAR_V : GENERIC_V;
  const float* P = solarNode ? SOLAR_P : GENERIC_P;
  const int n = solarNode ? sizeof(SOLAR_V) / sizeof(SOLAR_V[0]) : sizeof(GENERIC_V) / sizeof(GENERIC_V[0]);
  if (volts <= V[0]) return 0;
  for (int i = 1; i < n; i++) {
    if (volts < V[i]) return P[i - 1] + (P[i] - P[i - 1]) * (volts - V[i - 1]) / (V[i] - V[i - 1]);
  }
  return 100;
}
