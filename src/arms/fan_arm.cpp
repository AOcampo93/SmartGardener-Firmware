#include "arms/fan_arm.h"

#include "config/config.h"

namespace arms {
namespace fan {

namespace {
#if defined(PIN_FAN)
constexpr int PIN = PIN_FAN;
#else
constexpr int PIN = -1;   // the active pinout does not define it: declared not installed
#endif
pulse::PulseArm arm_("fan", "GPIO42", PIN, limits::FAN_CEILING_S);
}  // namespace

pulse::PulseArm& arm() { return arm_; }

}  // namespace fan
}  // namespace arms
