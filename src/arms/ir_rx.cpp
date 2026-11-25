// ===========================================================================
// ir_rx.cpp — See ir_rx.h.
// ===========================================================================
#include "arms/ir_rx.h"

#include <Arduino.h>
#include <IRrecv.h>
#include <IRutils.h>
#include <string.h>

#include "arms/remote_logic.h"
#include "config/pins_prod.h"

namespace arms {
namespace ir {
namespace {

// Values validated on the bench: a 1024-pulse buffer and 50 ms of silence to
// consider a frame closed.
constexpr uint16_t CAPTURE_BUFFER = 1024;
constexpr uint8_t  SILENCE_MS    = 50;
// Frames with fewer pulses than this are discarded as noise (window light,
// fluorescent lamps).
constexpr uint8_t  UNKNOWN_THRESHOLD = 12;

IRrecv*            receiver_ = nullptr;
decode_results     capture_;
remote::LearningWindow window_;
char               requestId_[protocol::MAX_REQUEST_ID];
bool               suspended_ = false;

void turnOffReceiver() {
  if (receiver_) receiver_->disableIRIn();
}

void fillBase(LearningResult& r) {
  memset(&r, 0, sizeof(r));
  strncpy(r.request_id, requestId_, sizeof(r.request_id) - 1);
}

}  // namespace

void begin() {
  // Built once and left switched off: IRrecv allocates its buffers here (about
  // 4 KB) and does not touch the pin until enableIRIn().
  if (!receiver_) {
    receiver_ = new IRrecv(PIN_IR_RX, CAPTURE_BUFFER, SILENCE_MS, true);
    receiver_->setUnknownThreshold(UNKNOWN_THRESHOLD);
  }
}

bool receiverOk() {
  if (window_.active) return true;   // it is in use right now: the pin is left alone
  pinMode(PIN_IR_RX, INPUT);
  delay(5);
  return receiver_ != nullptr && digitalRead(PIN_IR_RX) != LOW;
}

bool learn(const char* request_id, uint8_t timeout_s, LearningResult& failure) {
  memset(&failure, 0, sizeof(failure));
  strncpy(requestId_, request_id, sizeof(requestId_) - 1);
  requestId_[sizeof(requestId_) - 1] = '\0';

  if (window_.active) turnOffReceiver();   // cancels the previous request
  window_.close();

  // The receiver idles the line HIGH and pulls it low when it receives. If it
  // is already LOW before listening, there is no receiver, it is unpowered or
  // miswired. This is checked BEFORE enableIRIn(): afterwards the pin belongs
  // to the receiver's interrupt.
  pinMode(PIN_IR_RX, INPUT);
  delay(5);
  if (!receiver_ || digitalRead(PIN_IR_RX) == LOW) {
    fillBase(failure);
    failure.ok    = false;
    failure.error = "receiver_error";
    return false;
  }

  window_.open(millis(), timeout_s);
  suspended_ = false;
  receiver_->enableIRIn();
  return true;
}

bool update(LearningResult& result) {
  if (!window_.active || suspended_) return false;

  if (receiver_->decode(&capture_)) {
    // NEC sends a short "still pressed" frame while the button is held: it is
    // not a new button, it is the previous one repeating. Keep listening (the
    // window is not closed).
    if (capture_.repeat) {
      receiver_->resume();
      return false;
    }

    const String name = typeToString(capture_.decode_type);
    const bool supported = protocol::irProtocolSupported(name.c_str()) &&
                          capture_.bits > 0 && capture_.bits <= 64 &&
                          protocol::irCodeValid(name.c_str(), capture_.value,
                                                    (uint16_t)capture_.bits);
    fillBase(result);
    if (supported) {
      result.ok = true;
      strncpy(result.ir_protocol, name.c_str(), sizeof(result.ir_protocol) - 1);
      result.code = capture_.value;
      result.bits = (uint16_t)capture_.bits;
    } else {
      // A real signal but outside the closed list (raw UNKNOWN, air
      // conditioner...): it is reported, a code is NOT invented.
      result.ok    = false;
      result.error = "unsupported";
    }
    turnOffReceiver();
    window_.close();
    return true;
  }

  if (window_.expired(millis())) {
    fillBase(result);
    result.ok    = false;
    result.error = "timeout";
    turnOffReceiver();
    window_.close();
    return true;
  }
  return false;
}

bool learning() { return window_.active; }

void suspend() {
  if (!window_.active || suspended_) return;
  turnOffReceiver();
  suspended_ = true;
}

void resume() {
  if (!window_.active || !suspended_) return;
  suspended_ = false;
  receiver_->enableIRIn();
}

}  // namespace ir
}  // namespace arms
