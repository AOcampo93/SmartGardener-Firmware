#include "arms/pump_arm.h"

#include "config/config.h"

namespace arms {
namespace pump {

namespace {
#if defined(PIN_PUMP)
constexpr int PIN = PIN_PUMP;
#else
constexpr int PIN = -1;
#endif
pulse::PulseArm arm_("valve", "GPIO41", PIN, limits::PUMP_CEILING_S);
}  // namespace

pulse::PulseArm& arm() { return arm_; }

}  // namespace pump
}  // namespace arms
