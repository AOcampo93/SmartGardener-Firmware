// ===========================================================================
// button.h -- The BOOT button (GPIO 0) as a HELD factory reset.
//
// NOTE: the classic ESP32 node on the SunFounder expansion board has no free
// status button: PIN_BUTTON is -1 there, because GPIO 0 carries the camera
// clock. This module exists for boards that do have a usable button; on the
// classic node begin() and update() do nothing and the button never reports
// a press.
//
// It replaces the "double reboot -> saved WiFi is erased" mechanism
// (main.cpp): that mechanism failed on real hardware -- moving the board
// before the 10 s grace period had passed was read as "I want to go back to
// the portal" and erased a network the user had just saved. Holding a button
// for 10 s in a row is an intention that an accidental power cut cannot
// fabricate on its own.
//
// GPIO 0 is a "strapping" pin (see the strapping section of
// config/pins_prod.h): that is a warning about driving it or holding it low
// AT BOOT, which is when the bootloader looks at it to choose download mode
// or normal execution. Reading it as an input with INPUT_PULLUP AFTER the
// node has already booted -- which is all this module does -- does not
// affect that decision: it is, in fact, the standard way of reusing the BOOT
// button as a factory reset on ESP32 boards instead of routing a new pin.
//
// It includes Arduino.h on purpose (pinMode/digitalRead/millis): like
// net/wifi_mgr.h and ui/led_state.h, it is not compiled in `pio test -e native`.
// ===========================================================================
#pragma once

#include <stdint.h>

namespace ui {
namespace button {

// How long the button must be held for it to count as a factory reset.
// Public so that whoever draws the progress LED can, if it wants, work with
// the same number instead of only the percentage given by progress().
constexpr uint32_t HELD_MS = 10000;

// Configures GPIO 0 (config/pins_prod.h: PIN_BUTTON) as INPUT_PULLUP and
// leaves the module ready, taking the real resting level as the starting
// point. Call ONCE in setup(), in any order relative to network/NVS/camera:
// the button depends on none of those.
void begin();

// Must be called on every pass of loop(), unconditionally. It reads the pin,
// applies debouncing (a mechanical contact bounces for a few ms when closing
// and opening) and tracks how long the stable "pressed" level has lasted.
// Never blocks: no delay(), everything is done with millis(), just like
// net/wifi_mgr.cpp and arms/canopy_fsm.cpp.
void update();

// Have the ~10 s of continuous holding just been completed? Returns true
// ONLY during the loop() pass in which update() detects that the deadline
// was reached: the next call to update() sets it back to false, even if the
// finger is still on the button. It is an EDGE flag that is valid for one
// pass, not a value that has to be "consumed" by reading it -- it can be
// asked as many times as needed within that same pass (e.g. once for the LED
// and once to trigger the NVS erase) and all of them see the same true. It
// does not return true again until the button is released and held for
// another full ~10 s: one press, one notification.
bool heldCompleted();

// Progress of the current press, from 0 to 100. It stays at 0 if the button
// is not pressed (or debouncing has not confirmed it yet) or if it has just
// been released; it reaches 100 as soon as HELD_MS is met and stays there
// while it keeps being held. Meant for the LED: ten seconds with a finger on
// the button and no sign that anything is happening feel endless, so whoever
// draws the LED reads this on every pass and gives visual feedback without
// keeping its own millis() count.
uint8_t progress();

// Is the button pressed right now, with debouncing already filtered? It is
// not needed for the factory reset itself (progress() and heldCompleted()
// are enough), but it is the missing piece for anyone who wants, for
// example, to tell "not pressed" apart from "pressing but progress not yet
// visible" on the LED.
bool pressed();

}  // namespace button
}  // namespace ui
