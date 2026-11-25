#include "arms/pulse_logic.h"

#include <string.h>

namespace arms {
namespace pulse {

const char* resultAck(Decision d) {
  switch (d) {
    case Decision::ACCEPTED:       return "ok";
    case Decision::BUSY:        return "busy";
    case Decision::INVALID:
    case Decision::OVER_CEILING: return "error";
  }
  return "error";
}

Decision Pulse::request(float value_s, uint32_t effective_ceiling_s, const char* decision_id,
                      uint32_t now_ms) {
  if (state_ != State::FREE) return Decision::BUSY;
  if (!decision_id || decision_id[0] == '\0' || strlen(decision_id) >= MAX_PULSE_DECISION)
    return Decision::INVALID;
  switch (limits::evaluate(value_s, effective_ceiling_s)) {
    case limits::Verdict::INVALID:        return Decision::INVALID;
    case limits::Verdict::OVER_CEILING:  return Decision::OVER_CEILING;
    case limits::Verdict::ACCEPTED:        break;
  }
  strcpy(decision_, decision_id);
  deadlineMs_    = limits::deadlineMs(value_s);
  startMs_   = now_ms;
  durationMs_ = 0;
  state_     = State::RUNNING;
  return Decision::ACCEPTED;
}

void Pulse::done(uint32_t now_ms) {
  if (state_ != State::RUNNING) return;
  durationMs_ = now_ms - startMs_;   // unsigned: survives the millis() wraparound
  state_ = State::FINISHED;
}

bool Pulse::expired(uint32_t now_ms, uint32_t margin_ms) const {
  return state_ == State::RUNNING && (now_ms - startMs_) >= deadlineMs_ + margin_ms;
}

bool Pulse::peekEnd(const char*& decision_id, uint32_t& duration_ms) const {
  if (state_ != State::FINISHED) return false;
  decision_id = decision_;
  duration_ms = durationMs_;
  return true;
}

void Pulse::ackPublished() {
  if (state_ == State::FINISHED) {
    state_ = State::FREE;
    decision_[0] = '\0';
  }
}

}  // namespace pulse
}  // namespace arms
