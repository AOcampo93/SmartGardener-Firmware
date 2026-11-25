// ===========================================================================
// light_arm.h — The `light` arm: the grow lamp driven by INFRARED with the
// emitter on IO4 (IRsend, IRremoteESP8266).
//
// It includes Arduino.h on purpose: it is not built in `pio test -e native`.
// The logic that can be tested without a board (timer, decision after a reboot,
// steps) lives in arms/remote_logic.h; what touches hardware, NVS and the clock
// is here.
//
// HOW THIS ARM WORKS:
//   - The node does NOT store codes: each command brings its own (`ir.on`,
//     `ir.off`, `ir.press`, `ir.step`) and here they are only emitted.
//   - No feedback. The remote does not say whether the lamp obeyed, and a
//     one-button remote that TOGGLES would make "turn on" switch it off. What
//     verifies it is the camera (main.cpp, a measurement before/after `on`).
//   - The light is a STATE: `on` held (no timer) or with a timer that the NODE
//     enforces, even with no WiFi or broker, and that SURVIVES a reboot (the
//     deadline in real time, UTC epoch, and the `off` code are saved in NVS;
//     see decideStartup in remote_logic.h).
//   - There is no brightness of its own nor blinking to measure: the
//     photometer measures total light without touching the lamp.
// ===========================================================================
#pragma once

#include <stdint.h>

#include "arms/remote_logic.h"
#include "protocol/ir_codes.h"

namespace arms {
namespace light {

// Channel as reported in /capabilities (`arms[].channel`) and in the arm
// registry (arms/registry.h). Informational for the server.
constexpr const char* CHANNEL = "IR:GPIO14";

// Is there an IR emitter in the active pinout? It depends on config/pins_*.h
// (PIN_IR_TX). If not, the arm is declared not installed instead of writing to
// someone else's pin.
bool installed();

// Prepares the emitter and reads from NVS a timer left pending from before the
// reboot (update() resolves it as soon as the time is known). Call in setup().
void begin();

// Emits `on` and, if `value_s` > 0, arms the timer (saving in NVS the
// real-time deadline and the `off` code, taken from `off`). `value_s` == 0:
// held on, no timer. Cancels any previous timer. false if the protocol cannot
// be emitted (the lamp was not touched).
bool turnOn(const protocol::IrCode& on, const protocol::IrCode* off,
              float value_s);

// Emits `off`, cancels the timer and its copy in NVS. false if it could not be emitted.
bool turnOff(const protocol::IrCode& off);

// `light:press`: emits the button once. It does not change the state the node
// believes (an extra button can switch on, off or change the mode; there is no
// feedback).
bool press(const protocol::IrCode& button);

// `light:dim`: emits `step` `steps` times (1-5) with the configured pause (350
// ms by default, remote_logic.h) between presses. BLOCKS for ~8 s at most (5
// steps with the maximum pause). false if `steps` is out of range or the
// protocol cannot be emitted.
bool intensity(const protocol::IrCode& step, uint8_t steps);

// Adjustable parameters (`ctl_cmd config`): wait after emitting before
// measuring with the camera, pause between `dim` steps and copies of each frame
// (remote_logic.h). They are clamped to the compiled limits. The defaults are
// what the firmware had fixed.
void setParams(const remote::LampParams& p);
remote::LampParams params();

// Ceiling of the `on` timer (s): the compiled one (16 h), or less if `ctl_cmd
// config` set a `max_value` for the light (0 = not configured). Never above the
// compiled one.
void setConfiguredCeiling(uint32_t seconds);
uint32_t effectiveCeilingS();

// One loop() iteration, UNCONDITIONAL: enforces the timer (emits `off` even
// with no network) and resolves the timer saved across a reboot. It never
// blocks for longer than one emission (~100 ms).
void update();

// Does the node believe the lamp is on? That is what it knew from its commands
// (held on or with a timer running), not a measurement.
bool isOn();

// How long the LAST emission (or series of emissions) took, in ms: the
// `duration_ms` of the ACK of a light command.
uint32_t durationMs();

// Camera measurement to verify the timer shutoff (supplied by main.cpp, which
// knows the camera and the calibration; arms/ does not import it).
//   open()    -> prepares the camera to measure; false if there is no camera or
//                calibration (then it emits ONCE, without verifying).
//   measure() -> luma 0-255 of one frame; false if it could not.
//   close()   -> returns the camera to JPEG. Whenever open() returned true.
struct Verifier {
  bool (*open)();
  bool (*measure)(float& luma);
  void (*close)();
};
void setVerifier(const Verifier& v);

// A state change that the node produced on its own (timer end, re-arm or
// shutoff after a reboot) and that the server did not order: it is reported
// with the `arm_state` event. `peekChange()` shows it WITHOUT consuming it (if
// there is no MQTT it is retried); `changePublished()` marks it as reported. A
// new `on`, `off` or `press` INVALIDATES it: the old state is no longer true.
// `unknown` = the shutoff could not be confirmed with the camera after 3
// emissions.
using StateChange = remote::LightChange;
bool peekChange(StateChange& change);
void changePublished();

}  // namespace light
}  // namespace arms
