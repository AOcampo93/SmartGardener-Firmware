// ===========================================================================
// button.cpp -- See button.h.
// ===========================================================================
#include "ui/button.h"

#include <Arduino.h>

#include "config/pins_prod.h"

namespace ui {
namespace button {
namespace {

// A mechanical pushbutton does not go from "open" to "closed" instantly: the
// contact bounces for a few ms before settling, both when closing and when
// opening. 30 ms is generous for a button of this kind (the usual reference
// is between 10 and 50 ms) without being noticeable as a delay to the person
// pressing it.
constexpr uint32_t DEBOUNCE_MS = 30;

int      previousRawLevel_   = HIGH;  // last level read, UNFILTERED
uint32_t tRawLevelChange_    = 0;     // millis() of the last change of that raw level

bool     stable_          = false;  // true = pressed, debouncing ALREADY filtered
uint32_t tPressStart_ = 0;      // millis() at which the current press started (only valid if stable_)

bool warnedThisPress_ = false;  // the hold notification was already given for THIS press
bool heldEvent_      = false;  // see button.h: edge flag, valid for a single update() pass

}  // namespace

void begin() {
  if (PIN_BUTTON < 0) return;   // board without a free button (pins_classic.h): there are no presses
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  // The real resting level is taken as the starting point instead of assuming
  // HIGH: if for whatever reason the node boots with a finger already on the
  // button, this reading is what makes update() start counting the press
  // from the very first moment instead of mistaking the initial level for a
  // "change" that would trigger debouncing needlessly.
  previousRawLevel_ = digitalRead(PIN_BUTTON);
  tRawLevelChange_  = millis();
  stable_            = (previousRawLevel_ == LOW);
  tPressStart_   = tRawLevelChange_;
}

void update() {
  // The notification from the previous pass is cleared BEFORE recomputing
  // anything: that is what makes heldCompleted() a single-pass flag
  // (button.h) and not something that has to be remembered and "consumed".
  heldEvent_ = false;
  if (PIN_BUTTON < 0) return;   // no button: there is never a press (pins_classic.h)

  const int      rawLevel = digitalRead(PIN_BUTTON);
  const uint32_t now      = millis();

  if (rawLevel != previousRawLevel_) {
    // The raw level has just moved: it may be the start of a bounce or of a
    // real change. It is not yet known which, so only the debounce timer is
    // restarted and the next pass is awaited.
    previousRawLevel_ = rawLevel;
    tRawLevelChange_  = now;
  } else if ((now - tRawLevelChange_) >= DEBOUNCE_MS) {
    // The raw level has stayed still for DEBOUNCE_MS without moving again:
    // it is a real change, not a bounce. It is adopted as the stable state if
    // it really differs from the previous stable one (if it did not change,
    // this branch repeats on every pass with no effect, which is exactly what
    // is expected while the button stays in one state).
    const bool newStable = (rawLevel == LOW);
    if (newStable != stable_) {
      stable_ = newStable;
      if (stable_) {
        // A genuinely new press begins: it starts its own timer and the
        // notification is re-armed so that it can fire again.
        tPressStart_      = now;
        warnedThisPress_  = false;
      }
      // On release (stable_ becomes false) nothing else is needed here:
      // progress() already goes back to 0 as soon as it is no longer "pressed".
    }
  }

  // Subtraction in unsigned uint32_t arithmetic gives the correct elapsed
  // time even if millis() has wrapped between tPressStart_ and now (same
  // reason as arms/canopy_fsm.cpp: after 49.7 days millis() goes back to
  // zero, and a naive comparison would miss the notification on exactly that day).
  if (stable_ && !warnedThisPress_ &&
      (now - tPressStart_) >= HELD_MS) {
    warnedThisPress_ = true;
    heldEvent_      = true;
  }
}

bool heldCompleted() {
  return heldEvent_;
}

uint8_t progress() {
  if (!stable_) return 0;
  const uint32_t elapsed = millis() - tPressStart_;  // see update() for the reason
  if (elapsed >= HELD_MS) return 100;
  return (uint8_t)((elapsed * 100) / HELD_MS);
}

bool pressed() {
  return stable_;
}

}  // namespace button
}  // namespace ui
