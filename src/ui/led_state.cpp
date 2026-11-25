// ===========================================================================
// led_state.cpp -- See led_state.h.
// ===========================================================================
#include "ui/led_state.h"

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

#include "config/pins_prod.h"

namespace ui {
namespace {

// Adafruit_NeoPixel and not neopixelWrite() -- EVEN THOUGH both speak WS2812.
// The reason was measured on the board, not assumed: neopixelWrite() takes the
// RMT peripheral on its own; arms/light_arm.cpp ALREADY drives that same
// peripheral with Adafruit_NeoPixel for the grow-light strip (strip_.begin()).
// Mixing the two ways of talking to the RMT in the same binary breaks both:
// the node log showed "RMT DRIVER ERR" on every call to neopixelWrite,
// exactly every FAST_HALF_PERIOD_MS (216 times in 35 s) -- the blink logic
// worked, the write did not. A single pixel in an object of its own avoids
// the collision without giving up the library ALREADY PROVEN on this board
// (the strip diagnostic confirmed the strip at 800 kHz; the LED diagnostic
// confirmed that this on-board LED responds).
Adafruit_NeoPixel pixel_(1, PIN_LED_RGB, NEO_GRB + NEO_KHZ800);

// Low brightness ON PURPOSE: this LED is not on a test bench, it is going to
// live in someone's living room. At 255 it dazzles; 30 looks perfectly fine at
// night without becoming a beacon. A single number for all three colors keeps
// the perceived brightness even across states.
constexpr uint8_t BRIGHTNESS = 30;

// Blink half-periods (on time = off time). "Slow" for NO_WIFI because the
// portal can stay open for minutes and there is no urgency; "fast" for
// CONNECTING because it is a matter of seconds and the lively blinking
// conveys "something is happening right now".
constexpr uint32_t SLOW_HALF_PERIOD_MS  = 700;
constexpr uint32_t FAST_HALF_PERIOD_MS = 150;

// How long the blue "sending a reading" flash lasts. It has to read as a
// blink of the eye, not as a state change -- that is why it is short and does
// not blink, it just turns on and off once.
constexpr uint32_t FLASH_MS = 150;

LedState baseState_ = LedState::NO_WIFI;   // see the reason for this value in begin(), led_state.h

// The flash is modeled as a time window with its own flag, not with a
// sentinel value inside flashUntil_ (e.g. 0 = "no flash"): millis() +
// FLASH_MS could overflow and coincide with that sentinel on the least
// expected day, and in this project millis() overflows are taken seriously
// (see net/wifi_mgr.cpp, arms/canopy_fsm.cpp).
bool     flashActive_ = false;
uint32_t flashUntil_  = 0;   // millis() at which the flash ends, only valid if flashActive_

// Last color actually written to the LED. It starts at a value that no real
// state produces (255 is not a multiple of BRIGHTNESS in any channel) to force
// the first call to update() to write, even if the first computed color
// happened to be "all off".
uint8_t lastR_ = 255, lastG_ = 255, lastB_ = 255;

// See led_state.h: while the grow strip is on, this LED stays silent so as not
// to fight it over the single RMT channel they share.
bool paused_ = false;

// Writes to the LED only if the requested color differs from the last one
// really written. Repeating the same color on every pass of the loop is not
// only wasted work: on some cloned WS2812s a constant refresh with no changes
// shows up as a subtle flicker, and avoiding it is free.
void writeRgb(uint8_t r, uint8_t g, uint8_t b) {
  if (PIN_LED_RGB < 0) return;   // board without a status RGB LED (pins_classic.h)
  if (r == lastR_ && g == lastG_ && b == lastB_) return;
  pixel_.setPixelColor(0, r, g, b);
  pixel_.show();
  lastR_ = r;
  lastG_ = g;
  lastB_ = b;
}

// Phase of a symmetric blink: true during the first half of each period,
// false during the second. It is computed each time from millis() -- it does
// not store "since when it started blinking" anywhere, so there is no state
// that can get out of sync or overflow: it is a pure function of "now".
bool onPhase(uint32_t half_period_ms) {
  return (millis() / half_period_ms) % 2 == 0;
}

}  // namespace

void begin() {
  pixel_.begin();
  // Brightness is carried in the color (BRIGHTNESS=30), not in setBrightness():
  // same criterion as arms/light_arm.cpp, so that a third place does not have
  // to remember that the scaling was already applied twice here.
  pixel_.setBrightness(255);
  // Turn the LED off explicitly instead of trusting its boot state (it may be
  // left in any residual color after a reset). The rest of the module state is
  // already correct thanks to the initializers above: baseState_ = NO_WIFI is
  // the only thing that can be stated with certainty about the node until
  // main.cpp calls setState() with whatever applies.
  writeRgb(0, 0, 0);
}

void setState(LedState state) {
  baseState_ = state;   // cheap: it does not touch the LED, update() decides what to paint
}

void sendFlash() {
  flashUntil_  = millis() + FLASH_MS;
  flashActive_ = true;
}

void update() {
  if (paused_) return;
  const uint32_t now = millis();

  if (flashActive_) {
    // Unsigned subtraction compared as int32_t: correct even if millis() has
    // wrapped between sendFlash() and this call (same pattern as
    // net/wifi_mgr.cpp and arms/light_arm.cpp for the same problem).
    if ((int32_t)(now - flashUntil_) < 0) {
      writeRgb(0, 0, BRIGHTNESS);   // blue: sending a reading
      return;
    }
    // The flash ended by itself. Whoever triggered it with sendFlash() does
    // not have to remember to restore anything: it falls back to the base state.
    flashActive_ = false;
  }

  switch (baseState_) {
    case LedState::NO_WIFI:
      writeRgb(0, onPhase(SLOW_HALF_PERIOD_MS) ? BRIGHTNESS : 0, 0);
      break;
    case LedState::CONNECTING:
      if (onPhase(FAST_HALF_PERIOD_MS)) writeRgb(BRIGHTNESS, BRIGHTNESS, 0);
      else                                       writeRgb(0, 0, 0);
      break;
    case LedState::WIFI_REJECTED:
      // Same half-period as CONNECTING (led_state.h explains why "fast"), but
      // in pure red -- never yellow nor solid red, so it is not confused with
      // "connecting" or with ERROR (see led_state.h).
      if (onPhase(FAST_HALF_PERIOD_MS)) writeRgb(BRIGHTNESS, 0, 0);
      else                                       writeRgb(0, 0, 0);
      break;
    case LedState::UNPAIRED:
      writeRgb(0, BRIGHTNESS, 0);
      break;
    case LedState::OPERATIONAL:
      writeRgb(0, 0, BRIGHTNESS);
      break;
    case LedState::ERROR:
      writeRgb(BRIGHTNESS, 0, 0);
      break;
  }
}

void pause(bool paused) { paused_ = paused; }

}  // namespace ui
