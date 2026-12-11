// Location privacy for published coordinates.
#ifndef LOCATION_PRIVACY_H
#define LOCATION_PRIVACY_H

#include <math.h>
#include <stdint.h>

typedef enum { GPS_PRIVACY_OFF = 0, GPS_PRIVACY_REDUCED = 1, GPS_PRIVACY_OBFUSCATED = 2 } GpsPrivacyMode;

// Degrees to the wire format (degrees * 100000).
// Rounds rather than adding random jitter, which could be averaged away over many messages.
inline int32_t locationE5(double degrees, GpsPrivacyMode mode) {
    switch (mode) {
        case GPS_PRIVACY_REDUCED:    return (int32_t)lround(degrees * 100.0) * 1000;
        case GPS_PRIVACY_OBFUSCATED: return (int32_t)lround(degrees * 1000.0) * 100;
        case GPS_PRIVACY_OFF:        break;
    }
    return (int32_t)(degrees * 100000);
}

#endif
