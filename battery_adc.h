// Charge estimate for a single lithium cell from its voltage.
#pragma once

// Below this the pin is not reading a cell (unconnected, no battery or wrong pin).
const float BATTERY_MIN_PRESENT_V = 2.0f;

// shortcut: resting-voltage table, reads high while charging and low under load; use a fuel gauge if that matters.
inline float batteryPercentFromVolts(float volts) {
  static const float V[] = {3.30f, 3.61f, 3.69f, 3.73f, 3.77f, 3.79f, 3.82f, 3.87f, 3.92f, 3.98f, 4.06f, 4.20f};
  static const float P[] = {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
  const int n = sizeof(V) / sizeof(V[0]);
  if (volts <= V[0]) return 0;
  for (int i = 1; i < n; i++) {
    if (volts < V[i]) return P[i - 1] + (P[i] - P[i - 1]) * (volts - V[i - 1]) / (V[i] - V[i - 1]);
  }
  return 100;
}
