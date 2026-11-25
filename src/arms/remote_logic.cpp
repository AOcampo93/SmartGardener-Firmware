// ===========================================================================
// remote_logic.cpp — See remote_logic.h.
// ===========================================================================
#include "arms/remote_logic.h"

#include <math.h>
#include <string.h>

namespace arms {
namespace remote {

uint32_t elapsedMs(uint32_t now_ms, uint32_t start_ms) {
  return (uint32_t)(now_ms - start_ms);   // unsigned: survives the overflow
}

bool hasExpired(uint32_t now_ms, uint32_t start_ms, uint32_t duration_ms) {
  return elapsedMs(now_ms, start_ms) >= duration_ms;
}

uint32_t remainingMs(uint32_t now_ms, uint32_t start_ms, uint32_t duration_ms) {
  const uint32_t t = elapsedMs(now_ms, start_ms);
  return t >= duration_ms ? 0u : duration_ms - t;
}

bool safeRepetition(const char* protocol) {
  if (!protocol) return false;
  static const char* const SAFE_PROTOCOLS[] = { "NEC", "NEC_LIKE", "LG", "RC5", "RC6", "JVC" };
  for (const char* p : SAFE_PROTOCOLS) if (strcmp(protocol, p) == 0) return true;
  return false;
}

uint16_t effectiveRepetitions(const char* protocol, uint32_t repetitions) {
  if (!safeRepetition(protocol)) return 0;
  if (repetitions < REPETITIONS_MIN) repetitions = REPETITIONS_MIN;
  if (repetitions > REPETITIONS_MAX) repetitions = REPETITIONS_MAX;
  return (uint16_t)(repetitions - 1);
}

LampParams factoryLampParams() {
  return { WAIT_DEFAULT_MS, PAUSE_DEFAULT_MS, REPETITIONS_DEFAULT };
}

bool validLampParams(const LampParams& p) {
  return p.wait_ms >= WAIT_MIN_MS && p.wait_ms <= WAIT_MAX_MS &&
         p.pause_ms >= PAUSE_MIN_MS && p.pause_ms <= PAUSE_MAX_MS &&
         p.repetitions >= REPETITIONS_MIN && p.repetitions <= REPETITIONS_MAX;
}

static uint32_t clamp(uint32_t v, uint32_t min, uint32_t max) {
  return v < min ? min : (v > max ? max : v);
}

LampParams clampLampParams(const LampParams& p) {
  return { clamp(p.wait_ms, WAIT_MIN_MS, WAIT_MAX_MS),
           clamp(p.pause_ms, PAUSE_MIN_MS, PAUSE_MAX_MS),
           clamp(p.repetitions, REPETITIONS_MIN, REPETITIONS_MAX) };
}

PlanOn scheduleOn(float value_s, uint32_t& duration_ms) {
  duration_ms = 0;
  if (isnan(value_s) || value_s <= 0.0f) return PlanOn::HELD;
  if (value_s > (float)LIGHT_CEILING_S) value_s = (float)LIGHT_CEILING_S;
  uint32_t ms = (uint32_t)lroundf(value_s * 1000.0f);
  if (ms == 0) ms = 1;
  duration_ms = ms;
  return PlanOn::TIMED;
}

uint32_t endEpoch(uint32_t now_epoch, uint32_t duration_s) {
  if (now_epoch == 0) return 0;
  return now_epoch + duration_s;
}

StartupDecision decideStartup(const SavedDeadline& deadline, uint32_t now_epoch,
                                 uint32_t ms_since_startup) {
  if (!deadline.exists) return { Startup::NOTHING, 0 };
  if (deadline.end_epoch == 0) return { Startup::TURN_OFF, 0 };

  if (now_epoch == 0) {
    if (ms_since_startup >= STARTUP_TIME_WAIT_MS) return { Startup::TURN_OFF, 0 };
    return { Startup::WAIT_FOR_TIME, 0 };
  }

  if (deadline.end_epoch <= now_epoch) return { Startup::TURN_OFF, 0 };
  const uint32_t rest = deadline.end_epoch - now_epoch;
  if (rest > LIGHT_CEILING_S + CLOCK_MARGIN_S) return { Startup::TURN_OFF, 0 };
  return { Startup::REARM, rest };
}

ShutoffTracking decideAfterShutoff(bool hasMeasurement, float before, float after,
                                      uint8_t emissions) {
  if (!hasMeasurement || isnan(before) || isnan(after)) return ShutoffTracking::NO_MEASUREMENT;
  if (before - after >= SHUTOFF_LUMA_THRESHOLD) return ShutoffTracking::CONFIRMED;
  if (emissions >= SHUTOFF_EMISSIONS_MAX) return ShutoffTracking::UNCONFIRMED;
  return ShutoffTracking::REEMIT;
}

bool validSteps(int steps) { return steps >= 1 && steps <= 5; }

}  // namespace remote
}  // namespace arms
