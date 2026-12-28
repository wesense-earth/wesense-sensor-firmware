#pragma once
// When a WiFi sensor with deep_sleep on goes to sleep, and for how long.
#include <stdint.h>

const uint32_t SLEEP_COLD_AWAKE_MS = 600000;  // after power-on or reset: time for settings, commands and updates
const uint32_t SLEEP_WAKE_LIMIT_MS = 30000;   // a wake that cannot send its readings gives up
const uint32_t SLEEP_LINGER_MS = 2000;        // lets the readings leave before the radio stops

// publishedAtMs is 0 until readings have been sent since this start
inline bool wifiSleepDue(bool timerWake, uint32_t nowMs, uint32_t publishedAtMs) {
  if (!timerWake) return nowMs >= SLEEP_COLD_AWAKE_MS;
  if (publishedAtMs) return nowMs - publishedAtMs >= SLEEP_LINGER_MS;
  return nowMs >= SLEEP_WAKE_LIMIT_MS;
}

// Keeps readings one interval apart
inline uint32_t wifiSleepMs(uint32_t intervalMs, uint32_t awakeMs) {
  return awakeMs < intervalMs ? intervalMs - awakeMs : 1000;
}
