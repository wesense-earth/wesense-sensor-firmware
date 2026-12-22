// How long to keep trying a sensor the bus scan found. Success resets the counters for starting and
// for read failures, but not the dropout count, so a sensor that keeps disconnecting is given up on.
#pragma once
#include <stdint.h>

const uint8_t MAX_START_ATTEMPTS = 5;   // failed starts in a row
const uint8_t MAX_READ_FAILURES = 3;    // failed reads in a row before the sensor counts as gone
const uint8_t MAX_DROPOUTS = 5;         // times it may go from working to gone, until the next restart

struct SensorHealth {
  uint8_t failedStarts = 0;
  uint8_t failedReads = 0;
  uint8_t dropouts = 0;
  bool gaveUp = false;
};

inline void startSucceeded(SensorHealth& h) { h.failedStarts = 0; h.failedReads = 0; }

inline void startFailed(SensorHealth& h) { if (++h.failedStarts >= MAX_START_ATTEMPTS) h.gaveUp = true; }

inline void readSucceeded(SensorHealth& h) { h.failedReads = 0; }

// Returns true when the sensor should now be treated as gone (it is then started again, unless given up on).
inline bool readFailed(SensorHealth& h) {
  if (++h.failedReads < MAX_READ_FAILURES) return false;
  h.failedReads = 0;
  if (++h.dropouts >= MAX_DROPOUTS) h.gaveUp = true;
  return true;
}
