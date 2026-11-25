// ===========================================================================
// ir_rx.h — Learning a remote-control button with the IR receiver on IO15
// (ir_cmd {kind:"learn"}).
//
// It includes Arduino.h on purpose (IRrecv): it is not built in
// `pio test -e native`; the countdown lives in arms/remote_logic.h
// (LearningWindow), which is tested there.
//
// NON-BLOCKING. learn() only opens a window and turns the receiver on;
// update() is called on every loop() iteration and checks whether something
// arrived or the time ran out. The receiver is OFF while no learning is in
// progress (no interrupts or noise from the receiver pin the rest of the time).
//
// What happens if a `light` command arrives while learning: it is EXECUTED,
// and the receiver is suspended during the emission (suspend()/resume(),
// called by light_arm.cpp) so it does not hear its own echo. The window keeps
// counting: the only thing lost is a button pressed in exactly those ~100 ms.
// Rejecting the command would lose a decision of the AI or the switch-off of a
// timer, which is worse.
// ===========================================================================
#pragma once

#include <stdint.h>

#include "protocol/ir_codes.h"
#include "protocol/protocol.h"

namespace arms {
namespace ir {

// What has to be uploaded to POST /api/device/ir/result when a learning
// session ends. `error` is one of timeout | unsupported | receiver_error if !ok.
struct LearningResult {
  char     request_id[protocol::MAX_REQUEST_ID];
  bool     ok;
  char     ir_protocol[protocol::MAX_IR_PROTOCOL];
  uint64_t code;
  uint16_t bits;
  const char* error;
};

// Prepares the receiver, switched off. Call once in setup().
void begin();

// Is the receiver fit to listen? This is what is declared in /capabilities
// (`ir_receiver`.ok): the receiver pin must idle HIGH. It does not touch the
// receiver if learning is in progress.
bool receiverOk();

// Opens a window of `timeout_s` seconds for `request_id` and turns the
// receiver on. A new request CANCELS the previous one (the server already
// considers it superseded: only one is alive per node). Returns false if the
// receiver is not in a state to listen (pin LOW at idle): in that case
// `failure` carries the `receiver_error` result, ready to upload.
bool learn(const char* request_id, uint8_t timeout_s, LearningResult& failure);

// One loop() iteration. Returns true ONCE when there is a result to upload
// (decoded code, protocol outside the list, or time ran out).
bool update(LearningResult& result);

bool learning();

// Turn the receiver off and back on around an emission of our own. No effect
// if no learning is in progress.
void suspend();
void resume();

}  // namespace ir
}  // namespace arms
