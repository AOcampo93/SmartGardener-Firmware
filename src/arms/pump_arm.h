// ===========================================================================
// pump_arm.h — The `valve` arm: the 12 V peristaltic pump switched by an S8050
// transistor. The pump is NEVER held on: it is always a pulse with a duration
// (`value` > 0), with a compiled ceiling of 300 s (arms/limits.h). All the
// behavior is in pulse_arm.h.
// ===========================================================================
#pragma once

#include "arms/pulse_arm.h"

namespace arms {
namespace pump {

pulse::PulseArm& arm();

}  // namespace pump
}  // namespace arms
