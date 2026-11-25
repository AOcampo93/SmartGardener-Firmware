// ===========================================================================
// remote_logic.h — The PURE logic of the infrared `light` arm.
//
// No Arduino.h on purpose: the clock and the time are injected, so the lamp
// timer, the decision after a reboot and the learning window are tested in full
// on a computer (`pio test -e native`), including the millis() overflow at 49.7
// days. The hardware (IRsend/IRrecv, NVS, the real clock) lives in light_arm.cpp
// and ir_rx.cpp.
//
// millis() ARITHMETIC. Everything is uint32_t and is always compared by
// SUBTRACTING: `(uint32_t)(now - start) >= duration`. It is correct even if
// millis() wrapped around between `start` and `now`. The signed pattern
// `(int32_t)(now - x) < 0` fails after 24.8 days (2^31 ms) between the two
// instants, and is not used here. The longest timer is 16 h (57,600,000 ms),
// far below the 49.7 days of uint32_t; as long as loop() checks it at least
// once every 49 days minus 16 h (it checks on every iteration), it cannot give
// a false "has not expired".
// ===========================================================================
#pragma once

#include <stdint.h>

namespace arms {
namespace remote {

// Compiled ceiling of the light timer: 16 h. It fits in a uint16_t, and matches
// the server's maximum light timer.
constexpr uint32_t LIGHT_CEILING_S = 57600;

// Pause between `light:dim` presses. A grow lamp with a stepped remote usually
// ignores a second frame that arrives sooner than ~250 ms (it takes it for the
// repeat of the first): 350 ms leaves margin without 5 steps exceeding ~1.4 s.
// NOT measured on the bench with the real lamp.
constexpr uint32_t STEP_PAUSE_MS = 350;

// ---------------------------------------------------------------------------
// Lamp parameters ADJUSTABLE from the app (`ctl_cmd config`). The defaults are
// what the firmware had compiled in (LAMP_WAIT_AFTER_IR_MS in config.h = 2000,
// STEP_PAUSE_MS = 350, a single emission); the limits are COMPILED and the node
// clamps to them (or rejects a configuration that exceeds them): the server
// cannot make it wait longer than reasonable. They are the same numbers as the
// server's light parameter limits; a test on each side pins them.
//   - wait after emitting `ir.on` before measuring "after" with the camera:
//     500-6000 ms. The timer shutoff re-emits up to 3 times, waiting this each
//     time (~20 s in the worst case), and the ACK of an `on` must arrive within
//     the server's 30 s sweep.
//   - pause between `light:dim` presses: 100-2000 ms (5 steps = 4 pauses, 8 s).
//   - repetitions of each code: 1-3, using the protocol's OWN repeat (see
//     safeRepetition).
// ---------------------------------------------------------------------------
constexpr uint32_t WAIT_DEFAULT_MS = 2000;
constexpr uint32_t WAIT_MIN_MS     = 500;
constexpr uint32_t WAIT_MAX_MS     = 6000;
constexpr uint32_t PAUSE_DEFAULT_MS  = STEP_PAUSE_MS;
constexpr uint32_t PAUSE_MIN_MS      = 100;
constexpr uint32_t PAUSE_MAX_MS      = 2000;
constexpr uint32_t REPETITIONS_DEFAULT = 1;
constexpr uint32_t REPETITIONS_MIN     = 1;
constexpr uint32_t REPETITIONS_MAX     = 3;
struct LampParams {
  uint32_t wait_ms;
  uint32_t pause_ms;
  uint32_t repetitions;
};

// ---------------------------------------------------------------------------
// Repeating a code WITHOUT pressing again
// ---------------------------------------------------------------------------
// A one-button remote TOGGLES: repeating the whole frame would be another press
// and would cancel an `on` or an `off` (worse: the safety shutoff). That is why
// `ir_repeats` does NOT resend the frame; it uses the `repeat` parameter of
// IRsend::send(), and only for protocols where, according to the
// IRremoteESP8266 2.9.0 code (the one in platformio.ini), that repetition is the
// one the protocol itself defines for "button held", which a receiver does not
// count as another press:
//   - NEC, NEC_LIKE: dedicated repeat frames (header + short, no data).   SAFE.
//   - LG: same (the repeat carries no data; the 32-bit LG too).          SAFE.
//   - RC5, RC6: the frame is resent with the SAME toggle bit (the library does
//     not flip it): by the specification it is the same held press.      SAFE.
//   - JVC: repeats the data without the header, which is the protocol's
//     repeat.                                                             SAFE.
//   - SAMSUNG, WHYNTER, PANASONIC, SHARP, NIKAI: the library resends the WHOLE
//     frame, identical to a new press.                                NOT SAFE.
//   - SONY, DISH: the library already sends its minimum repeats (2 and 3) by
//     design; no more are added (it cannot be told apart from pressing
//     again).                                                         NOT SAFE.
// For the not-safe ones `ir_repeats` is ignored (always 1). Better one frame
// than two presses.
bool safeRepetition(const char* protocol);
// The `repeat` argument of IRsend::send() for `repetitions` (1-3) copies of the
// code: `repetitions - 1` if the protocol allows it without pressing again, 0
// if not.
uint16_t effectiveRepetitions(const char* protocol, uint32_t repetitions);

LampParams factoryLampParams();
// Are all three within the compiled limits?
bool validLampParams(const LampParams& p);
// Clamps each one to its range (defense in depth in case something came from NVS or the server).
LampParams clampLampParams(const LampParams& p);

// After a reboot with a saved timer and NO NTP time, how long to wait for it to
// arrive before switching off for safety. A router takes 2-3 min to come back
// after a power cut; 5 min covers that case without leaving the lamp on
// indefinitely if the WiFi does not return.
constexpr uint32_t STARTUP_TIME_WAIT_MS = 300000;

// Margin over the ceiling beyond which a saved deadline stops looking credible:
// if the end is more than 16 h + 60 s in the future, the saved clock and the
// current one are not consistent (the deadline was written with a wrong time)
// and the lamp is switched off instead of trusting it.
constexpr uint32_t CLOCK_MARGIN_S = 60;

// ---------------------------------------------------------------------------
// Timer in millis() milliseconds
// ---------------------------------------------------------------------------
uint32_t elapsedMs(uint32_t now_ms, uint32_t start_ms);
bool     hasExpired(uint32_t now_ms, uint32_t start_ms, uint32_t duration_ms);
uint32_t remainingMs(uint32_t now_ms, uint32_t start_ms, uint32_t duration_ms);

// ---------------------------------------------------------------------------
// light:on — held on or with a timer?
// ---------------------------------------------------------------------------
enum class PlanOn { HELD, TIMED };

// `value_s` already validated (0 <= value_s <= LIGHT_CEILING_S by parseOrder()).
// 0 = held on: no timer. > 0 = timed; `duration_ms` comes out in [1,
// LIGHT_CEILING_S * 1000]. An out-of-range value is clipped to the ceiling
// instead of overflowing: the node does not trust its input.
PlanOn scheduleOn(float value_s, uint32_t& duration_ms);

// ---------------------------------------------------------------------------
// Deadline in REAL TIME (UTC epoch), the one that survives a reboot
// ---------------------------------------------------------------------------
// End of the timer as a UTC epoch, or 0 if there is no time (now_epoch == 0):
// without a time no deadline is invented.
uint32_t endEpoch(uint32_t now_epoch, uint32_t duration_s);

struct SavedDeadline {
  bool     exists;           // was there a pending timer in NVS?
  uint32_t end_epoch;     // 0 = saved WITHOUT a time: the real deadline is unknown
  uint32_t from_epoch;   // 0 = unknown
};

enum class Startup {
  NOTHING,           // there was no timer
  TURN_OFF,         // emit `off` now (expired, unreadable deadline, or no time after the limit)
  REARM,        // keep counting `remaining_s` seconds
  WAIT_FOR_TIME,   // still no NTP time: ask again later
};

struct StartupDecision {
  Startup action;
  uint32_t remaining_s;    // only with REARM
};

// What to do with a timer saved at boot.
//   - No saved deadline: NOTHING.
//   - Saved deadline without a real time (end_epoch 0): it is not known when it
//     ended -> TURN_OFF. This is the safe direction: a lamp left on is a broken
//     photoperiod; a lamp switched off early is only a delay.
//   - With a time: if end <= now, TURN_OFF; otherwise REARM the rest (and if the
//     rest exceeds ceiling + margin, the clock is not credible: TURN_OFF).
//   - With no time (now_epoch 0): WAIT_FOR_TIME until STARTUP_TIME_WAIT_MS since
//     boot; past that limit, TURN_OFF.
StartupDecision decideStartup(const SavedDeadline& deadline, uint32_t now_epoch,
                                 uint32_t ms_since_startup);

// ---------------------------------------------------------------------------
// light:dim
// ---------------------------------------------------------------------------
// Steps 1..5. Anything else is invalid (the command was already rejected in
// parseOrder(); this is the belt and braces of the arms layer).
bool validSteps(int steps);


// ---------------------------------------------------------------------------
// Timer shutoff VERIFIED with the camera
// ---------------------------------------------------------------------------
// The timer's `off` is a single IR frame with no feedback: if it is lost, the
// lamp stays on and nobody knows. After emitting it the node measures with the
// camera (as it already does for `on`) and decides with this function.
//
// Criterion: DIFFERENTIAL, the same threshold the server uses for `on` (10.0 on
// the raw 0-255 scale), but reversed: the shutoff is accepted as good if the
// light DROPPED by at least SHUTOFF_LUMA_THRESHOLD relative to the measurement
// taken just before emitting. There is no way to know in absolute terms whether
// "there is light": in daylight the camera cannot tell a lit lamp from an unlit
// one without a "before". If it did not drop, it re-emits, up to
// SHUTOFF_EMISSIONS_MAX emissions in total (the first + 2 retries). This is
// also safe with a remote that TOGGLES: if the lamp was already off, the first
// frame switches it ON (the light rises, does not drop), the retry switches it
// off again (it drops) and it is confirmed; there is no "extra" emission that
// leaves the lamp in the wrong state, except by exhausting the retries.
constexpr float   SHUTOFF_LUMA_THRESHOLD     = 10.0f;
constexpr uint8_t SHUTOFF_EMISSIONS_MAX   = 3;

enum class ShutoffTracking {
  CONFIRMED,      // the light dropped: really off
  REEMIT,        // it did not drop and emissions remain: another `off` frame
  UNCONFIRMED,   // it did not drop after SHUTOFF_EMISSIONS_MAX emissions: unknown state
  NO_MEASUREMENT,      // the camera could not measure (or no calibration): taken as off
};

// `emissions` = those already made (>= 1). `before`/`after`: luma 0-255.
ShutoffTracking decideAfterShutoff(bool hasMeasurement, float before, float after,
                                      uint8_t emissions);

// ---------------------------------------------------------------------------
// State change pending to be reported to the server (`arm_state`)
// ---------------------------------------------------------------------------
// It is invalidated when a new command (on/off/press) takes over: an old
// `arm_state` published AFTER that command would report the lamp as off while it
// is on.
struct LightChange {
  bool     exists        = false;
  bool     isOn  = false;
  bool     unknown = false;   // the shutoff could not be confirmed: "unknown"
  uint32_t since      = 0;        // UTC epoch; 0 = omit
  uint32_t until      = 0;
};

class PendingChange {
 public:
  void set(bool isOn, bool unknown, uint32_t since, uint32_t until) {
    c_.exists = true; c_.isOn = isOn; c_.unknown = unknown;
    c_.since = since; c_.until = until;
  }
  void invalidate() { c_.exists = false; }
  bool peek(LightChange& output) const { if (!c_.exists) return false; output = c_; return true; }
  void consume() { c_.exists = false; }
 private:
  LightChange c_;
};

// ---------------------------------------------------------------------------
// Learning window (ir_cmd learn): counts with millis(), non-blocking.
// ---------------------------------------------------------------------------
struct LearningWindow {
  bool     active     = false;
  uint32_t start_ms  = 0;
  uint32_t duration_ms = 0;

  void open(uint32_t now_ms, uint32_t timeout_s) {
    active = true; start_ms = now_ms; duration_ms = timeout_s * 1000u;
  }
  bool expired(uint32_t now_ms) const {
    return active && hasExpired(now_ms, start_ms, duration_ms);
  }
  void close() { active = false; }
};

}  // namespace remote
}  // namespace arms
