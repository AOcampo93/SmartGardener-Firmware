// ===========================================================================
// calibration.h — Conversion of raw readings into meaningful quantities.
//
// Without Arduino.h: it is pure logic and is tested on the desktop.
// Isolating it here is what lets `soil_moisture.cpp` just read the ADC and
// delegate, and lets a probe change leave all of this untouched.
// ===========================================================================
#pragma once

namespace sensors {

// Raw ADC value -> percentage 0-100.
//
// The soil sensor's scale is INVERTED: the more water, the lower the reading.
// That is why `adcDry` must be GREATER than `adcWet`; otherwise the calibration
// is wrong and NAN is returned instead of a plausible but false number.
//
// Values outside the calibrated range are clamped to 0 or 100: a probe drier
// than "in air" is still 0 % moisture, not a negative.
float normalizeHumidity(int raw, int adcDry, int adcWet);

// LDR voltage divider -> relative light level 0-100.
// These are not lux: an LDR does not measure lux, and pretending it does would
// be lying to the backend. A BH1750 sensor, which does give lux, would be the upgrade.
float normalizeRelativeLight(int raw, int adcMax);


/** Is the DHT11 temperature/humidity pair a credible measurement, or an empty
 *  frame that slipped through because its checksum is valid? See calibration.cpp. */
bool plausibleFrame(float t, float h);

}  // namespace sensors


