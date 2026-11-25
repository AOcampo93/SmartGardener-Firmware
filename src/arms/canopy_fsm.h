// ===========================================================================
// canopy_fsm.h — State machine of the canopy arm.
//
// The most dangerous arm in the system: a worm-gear motor with plenty of
// torque to not notice that it has caught a branch, the plant or a hand. The
// timeout is NOT optional.
//
// That is why the logic lives here, separated from the hardware and WITHOUT
// Arduino.h: time and the reading of the limit switches are injected, so the
// safety behavior can be tested entirely on a computer, including the millis()
// overflow at 49 days. Testing that with a real motor would require leaving
// the node powered on for seven weeks.
// ===========================================================================
#pragma once

#include <stdint.h>

namespace arms {

enum class Direction { UP, DOWN };

enum class CanopyState {
  STOPPED,      // idle, motor off
  MOVING,    // motor running, waiting for the limit switch
  ARRIVED,       // limit switch reached, motor stopped
  TIMEOUT,     // time ran out: motor CUT and the failure is reported
};

class CanopyFSM {
 public:
  // Starts a movement. `now_ms` is the system clock (millis()).
  void start(Direction dir, uint32_t now_ms, uint32_t timeout_ms);

  // Called on every loop iteration. `finalReached` is the reading of the
  // switch that corresponds to the current direction.
  // Returns the resulting state; MOVING means "keep going, do not stop".
  CanopyState update(uint32_t now_ms, bool finalReached);

  // How long it has been running. Correct even if millis() has overflowed.
  uint32_t elapsed(uint32_t now_ms) const;

  CanopyState state() const    { return state_; }
  Direction   direction() const { return direction_; }
  bool        motorShouldRun() const { return state_ == CanopyState::MOVING; }

  void stop();

 private:
  CanopyState state_    = CanopyState::STOPPED;
  Direction   direction_ = Direction::UP;
  uint32_t    start_ms_ = 0;
  uint32_t    timeout_ms_ = 0;
};

}  // namespace arms
