// ===========================================================================
// pulse_logic.h — The state machine of a PULSE arm (12 V pump and fan). No
// Arduino.h: time comes in as a parameter.
//
//   FREE ──request()──> RUNNING ──done()──> FINISHED ──ackPublished()──> FREE
//
// The caller (pulse_arm.cpp) drives the pin and the hardware timer; here we
// only decide.
//
// A NEW COMMAND WHILE THE ARM IS NOT FREE IS REJECTED (BUSY); it does not
// replace the timer. Reasons:
//   - Replacing would allow chaining 300 s commands that restart each other and
//     keep the pump open with no limit: the per-command ceiling would not be a
//     ceiling on continuous time.
//   - The measured `duration_ms` would belong to two commands at once and the
//     ACK of the first would lie.
//   - Rejecting is the safe choice: the pin stays as it was and the server
//     already spaces commands out with its cooldown.
// "Not free" includes FINISHED (the ACK of the previous command has not been
// sent yet): that way the deferred ACK is never overwritten by another
// command's.
// ===========================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "arms/limits.h"

namespace arms {
namespace pulse {

constexpr size_t MAX_PULSE_DECISION = 40;   // = protocol::MAX_DECISION

enum class State { FREE, RUNNING, FINISHED };

enum class Decision {
  ACCEPTED,
  INVALID,
  OVER_CEILING,
  BUSY,
};

// The `result` of the ACK of a REJECTED command (executed:false): `busy` if the
// arm was running (it is not a fault), `error` for the rest. ACCEPTED is not
// answered at rejection time (the ACK goes out when the pulse ends, with "ok").
const char* resultAck(Decision d);

class Pulse {
 public:
  // Decides a command of `value_s` s under the given effective ceiling. If it
  // accepts, it moves to RUNNING and stores `decision_id` for the deferred ACK
  // (an empty id, or one that does not fit, is rejected as INVALID: it is not
  // truncated, the ACK would come back with a different id).
  Decision request(float value_s, uint32_t effective_ceiling_s, const char* decision_id,
                 uint32_t now_ms);

  // The hardware reports that the pin is already LOW. Measures `durationMs()`.
  // Does nothing if it was not RUNNING.
  void done(uint32_t now_ms);

  // Safety net in case the hardware timer did not fire: has the deadline (plus
  // `margin_ms`) passed with the arm still RUNNING?
  bool expired(uint32_t now_ms, uint32_t margin_ms) const;

  // Is there an end not yet reported? Gives the decision and the measured time
  // WITHOUT consuming them (if there is no MQTT it is retried).
  bool peekEnd(const char*& decision_id, uint32_t& duration_ms) const;
  void ackPublished();

  State   state() const { return state_; }
  bool     running() const { return state_ == State::RUNNING; }
  uint32_t deadlineMs() const { return deadlineMs_; }
  uint32_t durationMs() const { return durationMs_; }

 private:
  State   state_ = State::FREE;
  uint32_t startMs_ = 0;
  uint32_t deadlineMs_ = 0;
  uint32_t durationMs_ = 0;
  char     decision_[MAX_PULSE_DECISION] = {0};
};

}  // namespace pulse
}  // namespace arms
