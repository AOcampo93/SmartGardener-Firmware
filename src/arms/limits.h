// ===========================================================================
// limits.h — The per-arm ceilings for `value`. Pure logic, no Arduino.h.
//
// TWO LEVELS, mirrored on the server:
//
//   1. COMPILED CEILING: absolute, cannot be changed without reflashing. Per
//      arm. It is the same number as the server's hard ceiling for that arm; if
//      they disagree, one of the two rejects commands the other considers
//      fine. A server test and a test here pin both numbers.
//   2. EFFECTIVE CEILING: the `max_value` the server sends in a `ctl_cmd
//      config`. It never exceeds the compiled one and, with no configuration
//      (0), IT IS the compiled one: the node adds nothing on top of what the
//      server already clips, and is only the last firewall if the server
//      fails.
//
// Figures (in seconds):
//   - pump (`valve`)  300  — 5 min of peristaltic pumping is already hundreds
//                            of ml, more water than an indoor pot can hold in
//                            one command. The AI stays at 60 s and the manual
//                            test at 15 s on the server: this is the ABSOLUTE
//                            cap that no configuration can raise.
//   - fan (`fan`)    3600  — one hour straight; no risk to the plant and the
//                            server leaves it the same.
//   - light (`light`) 57600 — 16 h.
//   - everything else 3600 — as always (VALUE_MAX in protocol.h).
// ===========================================================================
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace arms {
namespace limits {

constexpr uint32_t PUMP_CEILING_S      = 300;
constexpr uint32_t FAN_CEILING_S = 3600;
constexpr uint32_t LIGHT_CEILING_S        = 57600;
constexpr uint32_t GENERAL_CEILING_S    = 3600;

// The compiled ceiling of `arm`. An unknown arm gets the general one, the
// lowest possible among those with no ceiling of their own.
inline uint32_t compiledCeiling(const char* arm) {
  if (!arm) return GENERAL_CEILING_S;
  if (strcmp(arm, "valve") == 0) return PUMP_CEILING_S;
  if (strcmp(arm, "fan") == 0)   return FAN_CEILING_S;
  if (strcmp(arm, "light") == 0) return LIGHT_CEILING_S;
  return GENERAL_CEILING_S;
}

// The effective ceiling: `configured_s` (0 = not configured) clipped to the
// compiled one. A `configured_s` greater than the compiled one does NOT raise
// it: that is a mistaken server (or a tampered frame) and the compiled one wins.
inline uint32_t effectiveCeiling(uint32_t compiled_s, uint32_t configured_s) {
  if (configured_s == 0) return compiled_s;
  return configured_s < compiled_s ? configured_s : compiled_s;
}

enum class Verdict {
  ACCEPTED,
  INVALID,         // NaN, infinity, <= 0 or under 1 ms: a pulse is neither held nor cancelled
  OVER_CEILING,   // above the effective ceiling: the pin is not touched
};

// Can a pulse of `value_s` seconds run under this effective ceiling? A value of
// 0 is NOT "held on" as it is for the light: the pump and the fan are always
// timed.
inline Verdict evaluate(float value_s, uint32_t effective_ceiling_s) {
  if (isnan(value_s) || isinf(value_s) || value_s * 1000.0f < 1.0f) return Verdict::INVALID;
  if (value_s > (float)effective_ceiling_s) return Verdict::OVER_CEILING;
  return Verdict::ACCEPTED;
}

// Milliseconds of the deadline (rounded to nearest). Only after ACCEPTED.
inline uint32_t deadlineMs(float value_s) { return (uint32_t)(value_s * 1000.0f + 0.5f); }

}  // namespace limits
}  // namespace arms
