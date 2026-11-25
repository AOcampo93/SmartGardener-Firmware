// ===========================================================================
// light.cpp — See light.h and sensors/sensors.h.
// ===========================================================================
#include <Arduino.h>
#include <math.h>

#include "camera/photometer.h"
#include "config/config.h"
#include "sensors/light.h"
#include "sensors/sensors.h"

namespace sensors {

float readLight() {
  // The "classic" sensor of the uniform interface always stays NAN: the camera
  // photometer does not fit the "just read it" model — it needs calibration.
  // The real measurement lives in measurePhotometer(), which main.cpp calls
  // separately and whose result goes to light_raw_natural/light_raw_artificial,
  // not to light_value (a camera node always sends light_value/natural/
  // artificial as null — honesty: it does not pretend to know how to convert
  // to a percentage).
  return NAN;
}

void measurePhotometer(int32_t calibratedExposure, int32_t calibratedGain,
                    const protocol::PhotoProfile& currentProfile,
                    float& rawNatural, float& rawArtificial) {
  rawNatural = rawArtificial = NAN;

  // 1. No calibration -> null.
  if (calibratedExposure < 0) return;

  // 2. Calibrated: ONE total-light measurement, with a time budget
  // (<= VERIFICATION_MAX_TIME_MS, including the camera reconfiguration). Camera
  // calls are blocking and cannot be aborted mid-frame, so the budget is checked
  // AFTERWARDS: if it was exceeded, the result is discarded even if the
  // measurement was valid — the photo is never lost because of this
  // (measureTotalLight() already leaves the camera in JPEG mode no matter what).
  // The lamp is NOT switched on or off to measure: the total light is measured
  // as it is, with the lamp on or off.
  const uint32_t start = millis();
  float total = NAN;
  const bool valid = photometer::measureTotalLight((int)calibratedExposure,
                                               (int)calibratedGain,
                                               currentProfile, total);
  const uint32_t elapsed = millis() - start;

  if (!valid) return;
  if (elapsed > VERIFICATION_MAX_TIME_MS) {
    Serial.printf("[photometer] measurement discarded: took %lu ms (> %lu).\n",
                  (unsigned long)elapsed, (unsigned long)VERIFICATION_MAX_TIME_MS);
    return;
  }

  // The TOTAL light travels in `light_raw_natural` (the server, without
  // `light_raw_artificial`, takes that raw value as the total).
  // `light_raw_artificial` stays null: there is no breakdown any more.
  rawNatural = total;
}

}  // namespace sensors
