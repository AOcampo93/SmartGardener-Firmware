// ===========================================================================
// light_calc.h — The photometer's math, with no hardware involved.
//
// The measurement is NOT normalized to 0-100 here — the server does that with
// the calibration in force at that moment ("the node no longer normalizes
// anything"), so this function only separates natural from artificial light and
// decides whether ambient drift invalidates the measurement.
//
// Header-only and with `inline` functions on purpose: no separate .cpp is
// needed (there is no state, not even a private `namespace {}`), and so the
// `[env:native]` filter in platformio.ini does not need touching for
// `pio test -e native` to compile it — including it is enough.
// ===========================================================================
#pragma once

#include <math.h>

namespace photometer {

struct Contribution {
  bool  valid;
  float natural;      // mean of the two measurements with the strip off
  float artificial;   // what the strip adds on top of that ambient light
  float drift;        // how much the ambient light moved BETWEEN those two measurements
};

// a1/a2: two measurements with the strip off, before and after. `lampOn`: one
// measurement with the strip on, between the two (A-B-A). Without this, a
// cloud or someone walking in front of the camera during the test would be
// mistaken for the strip's contribution — the real case observed in testing
// ("switching the light on made the scene 7 % darker").
//
// `valid = drift < |artificial|`: if the ambient light moved more than the
// strip contributed, the number means nothing and the node must say so
// (honesty) instead of returning data that looks real.
inline Contribution evaluateContribution(float a1, float lampOn, float a2) {
  Contribution r;
  r.natural    = (a1 + a2) * 0.5f;
  r.artificial = lampOn - r.natural;
  r.drift     = fabsf(a2 - a1);
  r.valid     = r.drift < fabsf(r.artificial);
  return r;
}

}  // namespace photometer
