// ===========================================================================
// sensors.cpp — Composition of the complete reading.
//
// This file does NOT know what hardware is behind each function. It calls them
// all, collects what they return, and the NANs take care of representing what
// is missing. Adding a new sensor means creating its .cpp and one line here —
// nothing else in the firmware changes.
// ===========================================================================
#include "sensors/sensors.h"

namespace sensors {

// Defined in air.cpp and soil_moisture.cpp; declared here so as not to
// clutter the public interface with startup details.
void startAir();
void startSoil();

void begin() {
  startAir();
  startSoil();
}

protocol::Reading readAll(uint32_t ts) {
  protocol::Reading l;
  protocol::initialize(l);   // everything NAN: the "nothing measured yet" state

  l.air_temp      = readAirTemp();
  l.air_humidity  = readAirHumidity();
  l.soil_moisture = readSoilHumidity();
  l.soil_temp     = readSoilTemp();

  // The camera photometer measures in "luma", not lux: the unit is declared
  // right away even though readLight() still returns NAN (pending calibration),
  // so that the day it stops doing so nobody has to remember to touch this file
  // too. light_natural/light_artificial stay NAN (initialize() already sets them
  // so): the breakdown by difference with the strip off/on is a later step that
  // light.cpp does not do yet.
  l.light_value = readLight();
  l.light_unit  = "luma";

  readNPK(l.npk_n, l.npk_p, l.npk_k);

  l.ts_device = ts;
  return l;
}

}  // namespace sensors
