// ===========================================================================
// fan_arm.h — The `fan` arm: a 12 V fan switched by an S8050 transistor. All
// the behavior (hardware timer, ceiling, deferred ACK) is in pulse_arm.h; only
// the pin and the compiled ceiling live here.
// ===========================================================================
#pragma once

#include "arms/pulse_arm.h"

namespace arms {
namespace fan {

// The same pin that `setup()` uses to force it LOW first thing.
pulse::PulseArm& arm();

}  // namespace fan
}  // namespace arms
