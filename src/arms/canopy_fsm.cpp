#include "arms/canopy_fsm.h"

namespace arms {

void CanopyFSM::start(Direction dir, uint32_t now_ms, uint32_t timeout_ms) {
  direction_  = dir;
  start_ms_  = now_ms;
  timeout_ms_ = timeout_ms;
  state_     = CanopyState::MOVING;
}

uint32_t CanopyFSM::elapsed(uint32_t now_ms) const {
  // Subtraction in unsigned uint32_t arithmetic gives the correct result even
  // if millis() overflowed between the start and now. That is the reason for
  // not storing the instant as an int64 nor comparing it with `>`: at 49.7
  // days millis() wraps back to zero, and a naive comparison would leave the
  // motor spinning indefinitely exactly when it should be cut.
  return now_ms - start_ms_;
}

CanopyState CanopyFSM::update(uint32_t now_ms, bool finalReached) {
  if (state_ != CanopyState::MOVING) return state_;

  // The limit switch takes priority over the timeout: if the canopy arrived
  // right at the time limit, it arrived.
  if (finalReached) {
    state_ = CanopyState::ARRIVED;
    return state_;
  }

  if (elapsed(now_ms) >= timeout_ms_) {
    state_ = CanopyState::TIMEOUT;   // the motor is cut all the same
    return state_;
  }

  return CanopyState::MOVING;
}

void CanopyFSM::stop() {
  state_ = CanopyState::STOPPED;
}

}  // namespace arms
