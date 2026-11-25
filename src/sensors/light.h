// ===========================================================================
// sensors/light.h — Declares the real signature of the light measurement.
//
// It used to be implicit in sensors.h (`float readLight();`, always NAN while
// there was no calibration). The node NO LONGER NORMALIZES: it sends the raw
// camera-photometer value, and the server computes the 0-100 with the
// calibration in force at THAT moment — so `readLight()` (declared in
// sensors.h, still there for the "classic" sensor consumed by the self-test)
// stays NAN forever, and the real measurement lives in `measurePhotometer()`, here.
//
// With Arduino.h on purpose (camera/photometer.h and arms/light_arm.h need it):
// it is not compiled in `pio test -e native`.
// ===========================================================================
#pragma once

#include <stdint.h>

#include "protocol/protocol.h"

namespace sensors {

// The real photometer measurement (TOTAL light only). It leaves
// rawNatural/rawArtificial at NAN unless there is a calibration
// (`calibratedExposure >= 0`, the NVS sentinel, same as
// store::Credentials::light_exposure) and the camera can measure.
//
// What each output holds:
//   · rawNatural   = the TOTAL light the camera sees (0-255), with the lamp
//     on or off: the lamp is NOT touched to measure. The name is the
//     contract's; the server, when it does not receive `light_raw_artificial`,
//     takes this raw value as the total.
//   · rawArtificial = always NAN (`light_artificial` goes null): without
//     millisecond or brightness control over an infrared remote there is no breakdown.
//
// `currentProfile` is the one the camera must recover when it finishes measuring
// (measureTotalLight() always does it, on success or failure). It does not touch
// NVS or store anything: whoever orchestrates the cycle (main.cpp) decides which
// setting to call with and what to do with the result.
void measurePhotometer(int32_t calibratedExposure, int32_t calibratedGain,
                    const protocol::PhotoProfile& currentProfile,
                    float& rawNatural, float& rawArtificial);

}  // namespace sensors
