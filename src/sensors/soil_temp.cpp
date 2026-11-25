// ===========================================================================
// soil_temp.cpp — Soil temperature.  STUB.
//
// There is no DS18B20 in the build. It returns NAN, which in the contract means
// "this node does not have that sensor" and travels as null to the backend. The
// AI simply will not have that data to decide with.
//
// To enable it the day the probe arrives:
//   1. Wire it to a free GPIO with its 4k7 pull-up — but mind the pins: the
//      expansion board has few spare ones, and the pins already used by the
//      DHT11, the soil probe, the fan, the pump and the IR modules must not be reused.
//   2. lib_deps += paulstoffregen/OneWire + milesburton/DallasTemperature
//   3. Fill in readSoilTemp() here. Nothing else in the firmware notices.
// ===========================================================================
#include <math.h>

#include "sensors/sensors.h"

namespace sensors {

float readSoilTemp() {
  return NAN;
}

}  // namespace sensors
