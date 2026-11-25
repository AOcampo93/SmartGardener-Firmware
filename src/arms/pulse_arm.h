// ===========================================================================
// pulse_arm.h — A transistor-driven PULSE arm: the fan (IO2) and the
// peristaltic pump (IO12), both 12 V through an S8050 with 220 ohm on the base
// and a 1N4007 flyback diode across the motor. It includes Arduino.h: it is not
// built in `pio test -e native`; the decision logic (ceiling, states) lives in
// pulse_logic.h and limits.h.
//
// SWITCHING OFF DOES NOT DEPEND ON loop(). There is one ONE-SHOT `esp_timer`
// per arm that, after `value` seconds, drives the pin LOW from the esp_timer
// task. Why that and not `millis()` in loop():
//   - loop() can be blocked for many seconds: `light:dim` up to ~2 s, a
//     `light:on` with camera verification 5-9 s, the DHT11 up to ~7 s, a photo,
//     a TLS upload. With the shutoff in loop(), a 10 s pump would water for 10
//     s plus however long that block lasts.
//   - esp_timer is already used in this firmware for the hard OTA limit, for
//     the same reason (main.cpp, armHardConfirmationLimit).
//   - The callback only does gpio_set_level(pin, 0) and leaves two atomic
//     variables (the end flag and the time). No Serial, malloc or mutex: it is
//     safe alongside the rest of the code, which only READS those variables
//     from loop(). The state machine (pulse_logic.h) is touched only by
//     loop(): neither the callback nor the network mutates it.
//   - It depends on no WiFi, broker or NTP: it switches itself off even if the
//     network is lost.
// `update()` (loop) does two things: pick up the end that the timer signalled,
// so the ACK can be sent, and a SAFETY NET in case the timer did not fire
// (deadline + 1 s with no end): it drives the pin LOW and closes the pulse
// anyway. It is only a backup; it is never the first thing to switch off.
//
// An honest limitation: if the node reboots in the middle of a pulse, the pin
// returns to LOW because `setup()` forces it first thing (and the S8050 with no
// base current cuts off). There is no timer that "survives" and none is
// needed: the pump and the fan are not a state, they are a pulse.
// ===========================================================================
#pragma once

#include <atomic>
#include <stdint.h>

#include "arms/pulse_logic.h"

namespace arms {
namespace pulse {

class PulseArm {
 public:
  // `pin` < 0: the active pinout does not define it -> not installed.
  PulseArm(const char* type, const char* channel, int pin, uint32_t compiledCeiling_s);

  bool installed() const { return pin_ >= 0; }
  // Installed and with its hardware timer created (begin() succeeded).
  bool operational() const { return pin_ >= 0 && timer_ != nullptr; }
  const char* type() const { return type_; }
  const char* channel() const { return channel_; }

  // Drives the pin LOW (again; `forceLow` already did it first thing in
  // setup()) and creates the timer. Call in setup().
  void begin();

  // Drives the pin LOW and nothing else. No state, no timer: for the FIRST line
  // of setup(), even before the timers exist.
  void forceLow() const;

  // Requests a pulse of `value_s`. ACCEPTED = the pin is already HIGH and the
  // timer armed. Any other answer leaves the pin as it was.
  Decision request(float value_s, const char* decision_id);

  // Switches off now (`fan:off`). true if it was running. The deferred ACK of
  // the command that switched it on is still sent, with the time really
  // measured.
  bool stop();

  // One loop() iteration, UNCONDITIONAL (like light::update()).
  void update();

  // The end not yet reported (see Pulse::peekEnd) and its confirmation.
  bool peekEnd(const char*& decision_id, uint32_t& duration_ms) const { return logic_.peekEnd(decision_id, duration_ms); }
  void endPublished() { logic_.ackPublished(); }

  bool isOn() const { return logic_.running(); }

  // Configurable effective ceiling (called with the `max_value` of `ctl_cmd
  // config`; 0 = not configured -> the compiled one). It never exceeds the
  // compiled one.
  void setConfiguredCeiling(uint32_t seconds) { configured_s_ = seconds; }
  uint32_t configuredCeiling() const { return configured_s_; }
  uint32_t compiledCeiling() const { return compiled_s_; }
  uint32_t effectiveCeiling() const { return limits::effectiveCeiling(compiled_s_, configured_s_); }

 private:
  static void onElapsed(void* self);
  void lower() const;

  const char* type_;
  const char* channel_;
  int         pin_;
  uint32_t    compiled_s_;
  uint32_t    configured_s_ = 0;
  Pulse       logic_;
  void*       timer_ = nullptr;   // esp_timer_handle_t
  // The only things the timer callback writes and loop() reads.
  std::atomic<bool>     end_{false};
  std::atomic<uint32_t> endMs_{0};
};

}  // namespace pulse
}  // namespace arms
