// ===========================================================================
// light_arm.cpp — See light_arm.h.
// ===========================================================================
#include "arms/light_arm.h"

#include <Arduino.h>
#include <IRsend.h>
#include <IRutils.h>
#include <Preferences.h>
#include <string.h>

#include "arms/ir_rx.h"
#include "arms/remote_logic.h"
#include "config/config.h"
#include "config/pins_prod.h"
#include "net/ntp.h"

namespace arms {
namespace light {
namespace {

using protocol::IrCode;

// --- State ---------------------------------------------------------------
bool     isOn_      = false;   // what the node believes, from its commands
uint32_t emissionDuration_ = 0;

// Running timer (in millis(), the one the node enforces).
bool     timer_   = false;
uint32_t startMs_       = 0;
uint32_t durationMs_     = 0;
IrCode offSaved_;              // the `off` it will switch itself off with
uint32_t fromEpoch_     = 0;
uint32_t endEpoch_       = 0;

// Timer inherited from before a reboot, pending resolution once the time is
// known (or STARTUP_TIME_WAIT_MS runs out).
bool                   waitingForStartup_ = false;
remote::SavedDeadline   startupDeadline_;

remote::PendingChange change_;

// What `ctl_cmd config` can adjust. By default, what was compiled in.
remote::LampParams params_ = remote::factoryLampParams();
uint32_t configuredCeiling_s_ = 0;   // 0 = not configured -> the compiled one
static_assert(remote::WAIT_DEFAULT_MS == LAMP_WAIT_AFTER_IR_MS,
              "the factory wait in remote_logic.h and the one in config.h are the same value");

Verifier verifier_ = { nullptr, nullptr, nullptr };

// NVS: its own namespace ("luz"), not the credentials one: it is written on
// every command with a timer and cleared when it expires, and must not touch
// the WiFi settings.
Preferences nvs_;

#if defined(PIN_IR_TX)
IRsend emitter_(PIN_IR_TX);
#endif

void saveDeadlineNvs() {
  nvs_.putBool("pend", true);
  nvs_.putUInt("fin", endEpoch_);
  nvs_.putUInt("desde", fromEpoch_);
  nvs_.putString("proto", offSaved_.protocol);
  nvs_.putULong64("code", offSaved_.code);
  nvs_.putUShort("bits", offSaved_.bits);
}

void clearDeadlineNvs() {
  // Only writes if there was something: flash has limited write cycles.
  if (nvs_.getBool("pend", false)) nvs_.putBool("pend", false);
}

// Emits a button. The receiver is suspended during the emission so it does not
// hear its own echo if learning is in progress (ir_rx.h).
// `withRepetition`: applies `ir_repeats` using the protocol's OWN repeat
// mechanism (remote::effectiveRepetitions: only where it is not equivalent to
// pressing again). The timer shutoff and the startup shutoff pass false: their
// safety comes from the camera verification with retry, not from a repetition.
bool emit(const IrCode& c, bool withRepetition = true) {
#if defined(PIN_IR_TX)
  if (!c.present) return false;
  const decode_type_t type = strToDecodeType(c.protocol);
  if (type == decode_type_t::UNKNOWN || type == decode_type_t::UNUSED) return false;
  ir::suspend();
  const uint16_t repeat = withRepetition ? remote::effectiveRepetitions(c.protocol, params_.repetitions) : 0;
  const bool ok = emitter_.send(type, c.code, c.bits, repeat);
  ir::resume();
  return ok;
#else
  (void)c;
  (void)withRepetition;
  return false;
#endif
}

void cancelTimer() {
  timer_ = false;
  waitingForStartup_ = false;
  clearDeadlineNvs();
}

// The timer expired (or the saved deadline had already passed): emits the saved
// `off`, VERIFIES it with the camera and re-emits it if the light did not drop
// (remote_logic.h, decideAfterShutoff), and reports the change. Without a
// camera or without calibration it emits once. It blocks for ~10 s at most in
// the worst case (3 emissions with a 2 s wait + a measurement each).
void completeTimer() {
  const uint32_t t0 = millis();
  const bool verifiable = verifier_.open && verifier_.measure && verifier_.close &&
                           verifier_.open();
  float before = NAN;
  bool hasBefore = verifiable && verifier_.measure(before);
  bool unknown = false;
  uint8_t emissions = 0;
  bool ok = false;

  for (;;) {
    ok = emit(offSaved_, false);
    emissions++;
    if (!verifiable) break;
    float after = NAN;
    delay(params_.wait_ms);   // the lamp does not react instantly (configurable)
    const bool hasAfter = verifier_.measure(after);
    const remote::ShutoffTracking v =
        remote::decideAfterShutoff(hasBefore && hasAfter, before, after, emissions);
    Serial.printf("[light] verified shutoff: emission %u, before %.1f, after %.1f -> %s\n",
                  (unsigned)emissions, before, after,
                  v == remote::ShutoffTracking::CONFIRMED ? "confirmed"
                  : v == remote::ShutoffTracking::REEMIT ? "did not drop: re-emitting"
                  : v == remote::ShutoffTracking::UNCONFIRMED ? "UNCONFIRMED"
                  : "no measurement");
    if (v == remote::ShutoffTracking::REEMIT) {
      before = after;   // the starting measurement of the next emission
      hasBefore = hasAfter;
      continue;
    }
    unknown = (v == remote::ShutoffTracking::UNCONFIRMED);
    break;
  }
  if (verifiable) verifier_.close();

  emissionDuration_ = millis() - t0;
  Serial.printf("[light] timer elapsed: off %s (%u emission(s)).\n",
                ok ? "emitted" : "NOT emitted", (unsigned)emissions);
  cancelTimer();
  isOn_ = false;
  change_.set(false, unknown, 0, 0);
}

void resolveStartup() {
  const remote::StartupDecision d =
      remote::decideStartup(startupDeadline_, network::ntp::epoch(), millis());
  switch (d.action) {
    case remote::Startup::NOTHING:
      waitingForStartup_ = false;
      break;
    case remote::Startup::WAIT_FOR_TIME:
      break;   // it will ask again on the next iteration
    case remote::Startup::TURN_OFF:
      Serial.println("[light] saved timer expired (or no reliable time): switching off.");
      waitingForStartup_ = false;
      completeTimer();
      break;
    case remote::Startup::REARM: {
      Serial.printf("[light] timer re-armed after reboot: %lu s remaining.\n",
                    (unsigned long)d.remaining_s);
      waitingForStartup_ = false;
      timer_ = true;
      startMs_     = millis();
      durationMs_   = d.remaining_s * 1000u;
      isOn_    = true;
      change_.set(true, false, startupDeadline_.from_epoch, startupDeadline_.end_epoch);
      break;
    }
  }
}

}  // namespace

bool installed() {
#if defined(PIN_IR_TX)
  return true;
#else
  return false;
#endif
}

void begin() {
#if defined(PIN_IR_TX)
  emitter_.begin();
#endif
  nvs_.begin("luz", false);
  isOn_ = false;
  timer_ = false;
  emissionDuration_ = 0;
  memset(&offSaved_, 0, sizeof(offSaved_));

  startupDeadline_ = { false, 0, 0 };
  if (nvs_.getBool("pend", false)) {
    startupDeadline_.exists         = true;
    startupDeadline_.end_epoch   = nvs_.getUInt("fin", 0);
    startupDeadline_.from_epoch = nvs_.getUInt("desde", 0);
    nvs_.getString("proto", offSaved_.protocol, sizeof(offSaved_.protocol));
    offSaved_.protocol[sizeof(offSaved_.protocol) - 1] = '\0';
    offSaved_.code = nvs_.getULong64("code", 0);
    offSaved_.bits = nvs_.getUShort("bits", 0);
    // The saved code is validated again: NVS is just another input, and an
    // unreadable `off` cannot be emitted.
    offSaved_.present = protocol::irCodeValid(offSaved_.protocol,
                                                      offSaved_.code, offSaved_.bits);
    if (!offSaved_.present) startupDeadline_.end_epoch = 0;   // -> TURN_OFF (without a code there is nothing to emit)
    waitingForStartup_ = true;
    Serial.printf("[light] timer saved in NVS (end epoch %lu): it will be resolved once the time is known.\n",
                  (unsigned long)startupDeadline_.end_epoch);
  }
}

bool turnOn(const IrCode& on, const IrCode* off, float value_s) {
  uint32_t duration = 0;
  const remote::PlanOn plan = remote::scheduleOn(value_s, duration);
  if (plan == remote::PlanOn::TIMED && (!off || !off->present)) return false;

  const uint32_t t0 = millis();
  if (!emit(on)) return false;
  emissionDuration_ = millis() - t0;

  // A new `on` command replaces any previous timer and voids any old arm_state
  // that had not yet been published.
  change_.invalidate();
  cancelTimer();
  isOn_ = true;

  if (plan == remote::PlanOn::TIMED) {
    timer_ = true;
    startMs_     = millis();
    durationMs_   = duration;
    offSaved_  = *off;
    // Real-time deadline for the reboot case. With no time (0) it is saved
    // anyway, but with end 0: after a reboot the deadline is unknown and the
    // lamp is switched off (remote_logic.h).
    const uint32_t nowEpoch = network::ntp::epoch();
    const uint32_t wholeSeconds = (duration + 999u) / 1000u;
    endEpoch_   = remote::endEpoch(nowEpoch, wholeSeconds);
    fromEpoch_ = nowEpoch;
    saveDeadlineNvs();
  }
  return true;
}

bool turnOff(const IrCode& off) {
  const uint32_t t0 = millis();
  if (!emit(off)) return false;
  emissionDuration_ = millis() - t0;
  change_.invalidate();
  cancelTimer();
  isOn_ = false;
  return true;
}

bool press(const IrCode& button) {
  const uint32_t t0 = millis();
  if (!emit(button)) return false;
  emissionDuration_ = millis() - t0;
  change_.invalidate();   // an extra button can change the lamp: the old state no longer holds
  return true;
}

bool intensity(const IrCode& step, uint8_t steps) {
  if (!remote::validSteps(steps) || !step.present) return false;
  const uint32_t t0 = millis();
  for (uint8_t i = 0; i < steps; i++) {
    if (i > 0) delay(params_.pause_ms);
    if (!emit(step)) return false;
  }
  emissionDuration_ = millis() - t0;
  return true;
}

void update() {
  if (waitingForStartup_) resolveStartup();
  if (timer_ && remote::hasExpired(millis(), startMs_, durationMs_)) completeTimer();
}

void setParams(const remote::LampParams& p) { params_ = remote::clampLampParams(p); }
remote::LampParams params() { return params_; }

void setConfiguredCeiling(uint32_t seconds) { configuredCeiling_s_ = seconds; }
uint32_t effectiveCeilingS() {
  const uint32_t compiled = remote::LIGHT_CEILING_S;
  return (configuredCeiling_s_ == 0 || configuredCeiling_s_ > compiled) ? compiled : configuredCeiling_s_;
}

bool isOn() { return isOn_; }

uint32_t durationMs() { return emissionDuration_; }

void setVerifier(const Verifier& v) { verifier_ = v; }

bool peekChange(StateChange& change) { return change_.peek(change); }

void changePublished() { change_.consume(); }

}  // namespace light
}  // namespace arms
