// ===========================================================================
// npk.cpp — Soil nitrogen, phosphorus and potassium.  STUB.
//
// There is no NPK probe (they are expensive and need RS485 with a MAX485). All
// three values travel as null.
//
// To enable it: MAX485 on a free UART, Modbus RTU protocol, and fill in
// readNPK() here. The rest of the firmware does not change.
// ===========================================================================
#include <math.h>

#include "sensors/sensors.h"

namespace sensors {

void readNPK(float& n, float& p, float& k) {
  n = p = k = NAN;
}

}  // namespace sensors
