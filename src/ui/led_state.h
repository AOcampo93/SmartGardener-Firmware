// ===========================================================================
// led_state.h -- The board's RGB LED (GPIO 48, PIN_LED_RGB in
// config/pins_prod.h) as a node status indicator, not a debugging aid.
//
// NOTE: the classic ESP32 node on the SunFounder expansion board has no
// status LED: PIN_LED_RGB is -1 there because no free pin is left. This
// module exists for boards that do have an RGB LED; on the classic node
// every write is skipped and the module does nothing visible.
//
// Why this module exists: the "double reboot -> erase WiFi" mechanism
// (main.cpp) erased the user's saved network twice in a single day because
// power was cut before the 10 s grace period had passed. Its replacement (a
// held button, GPIO 0) is only useful if the node can TELL what state it is
// in without a serial monitor attached -- that is what this file is about.
//
// Vocabulary requested by the user, with the gaps filled in:
//   green blinking slowly -> no WiFi configured, the portal is open
//   yellow blinking       -> connecting to WiFi, setting the clock, or
//                            paired and running its power-on test
//                            (self-test + first reading with photo, see
//                            main.cpp)
//   red blinking fast     -> the router rejected the saved password,
//                            returning to the portal in a few seconds
//   solid green           -> WiFi is up, not yet paired with a plant
//   solid blue            -> the power-on test passed: truly operational,
//                            not just "paired" (normal state)
//   short blue flash      -> sending a reading
//   solid red             -> terminal error, the node cannot continue
//
// CONNECTING, not a new state, for "running its power-on test" (request: "make
// it obvious that the node is doing its test"): the three situations -- WiFi,
// NTP, self-test -- share the same real meaning for whoever looks at the board
// from across the room, "something is happening, it is not ready yet", and
// that is exactly the vocabulary this color already had. One color per
// internal step would require that person to memorize distinctions that are
// of no use to them; all they need to know is when they CAN already trust the
// node, and that is marked by the jump to solid blue.
//
// BLINKING RED, not solid red, for "password rejected" (request, point 2):
// solid red ALREADY means "terminal error, no way back" (LedState::ERROR,
// further down), and this is exactly the opposite -- the node DOES recover on
// its own, returning to the portal in a few seconds (main.cpp). Confusing the
// two would make whoever looks at the board from across the room believe the
// node broke when in fact all that is needed is to type the password again.
// Red (not a new color) because it is the only color in this palette that
// already means "this will not fix itself by just looking at it" -- and
// BLINKING because blinking has always meant in this vocabulary "something is
// happening right now" (NO_WIFI, CONNECTING), while solid means "this is the
// state it stayed in". Fast, not slow, for the same reason CONNECTING is
// already fast: it is a notice lasting a few seconds, not a wait of minutes
// like the open portal.
//
// It includes Arduino.h on purpose (Adafruit_NeoPixel needs it): like
// net/wifi_mgr.h, this is not compiled in `pio test -e native`. It uses
// Adafruit_NeoPixel for this LED's single pixel, NOT the core's
// neopixelWrite() -- both APIs drive the same RMT peripheral, and
// arms/light_arm.h already takes it with Adafruit_NeoPixel for the grow-light
// strip. Mixing them in the same binary threw "RMT DRIVER ERR" on every write
// (see led_state.cpp).
// ===========================================================================
#pragma once

#include <stdint.h>

namespace ui {

// BACKGROUND states of the node. The "sending a reading" flash is
// deliberately NOT one of them: it is a transient overlay (see sendFlash())
// that is painted on top and then returns the LED to this background state by
// itself, without the caller having to remember to restore anything.
enum class LedState : uint8_t {
  NO_WIFI,         // configuration portal open, no saved credentials
  CONNECTING,       // joining WiFi, waiting for NTP, or paired and running its power-on test
  WIFI_REJECTED,   // the router rejected the saved password -- returns to the portal by itself
  UNPAIRED,     // WiFi is up, but the node is not yet paired with a plant
  OPERATIONAL,        // the power-on test passed: truly running, the normal state
  ERROR,            // terminal failure (e.g. BRAND_INVALID) -- the node cannot continue
};

// Turns the LED off and leaves the module ready. Call ONCE in setup(), before
// the first update(). It does not set any LedState by itself: the default
// background state is NO_WIFI because, until the caller says otherwise, it is
// the only thing that can be stated about the node with certainty.
void begin();

// Stores which background state is current. CHEAP on purpose: it does not
// touch the LED, so it can be called on every pass of the main loop at no
// cost -- update() is the one that decides, with millis(), what to really paint.
void setState(LedState state);

// Triggers the short blue "sending a reading" flash. It is overlaid on
// whatever background state is current and, once its time is up, the LED
// returns by itself to that background state -- calling this and forgetting
// about it is the correct use.
void sendFlash();

// Must be called on every pass of loop(), unconditionally. It decides with
// millis() which color is due (background or flash) and only writes to the LED
// when the color really changes from the last write -- repeating the same
// color on every pass is wasted work and can also flicker badly. Never
// blocks: there is not a single delay() in here.
void update();

/**
 * Silences the status LED while something else uses the same peripheral.
 *
 * Adafruit_NeoPixel shares ONE RMT channel among all its instances, and
 * recreates it every time it switches pin (its own code says so). With the
 * grow strip on, this LED blinking would be destroying and recreating that
 * channel several times per second while the strip tries to hold on.
 *
 * While paused the LED keeps the last color it wrote: it is not turned off,
 * it simply stops being refreshed. A frozen blink for a few seconds is
 * preferable to a strip that does not light up.
 */
void pause(bool paused);

}  // namespace ui
