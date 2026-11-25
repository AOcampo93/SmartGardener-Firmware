// ===========================================================================
// camera/photometer.h — The photometer: the camera reconfigured to GRAYSCALE
// with fixed exposure/gain, and the guarantee that the photo is not lost nor is
// the camera left half-way in GRAYSCALE no matter what.
//
// It returns the raw value — there is no normalization here, the server does
// that.
//
// With Arduino.h and esp_camera.h on purpose: it is not compiled in
// `pio test -e native`. The math that IS tested that way lives in
// sensors/light_calc.h.
// ===========================================================================
#pragma once

#include <stdint.h>

#include "protocol/protocol.h"

namespace photometer {

// Deinit -> init GRAYSCALE QVGA (fb_count=2, GRAB_LATEST) ->
// silenceCameraLog() (NECESSARY: without it, a log from cam_task can bring the
// node down by overflowing its 4 KB stack) -> setExposure(exposure, gain) ->
// validateGrayscaleFormat() (up to 3 frames). false if anything fails — in
// that case the caller must NOT try to measure, and must restore JPEG anyway.
bool reconfigureGrayscale(int exposure, int gain);

// Changes exposure/gain with the camera ALREADY in GRAYSCALE (reconfigureGrayscale()
// must have been called before, once): a few I2C registers, not a full driver
// restart. For the calibration sweep (up to 24 cells), reinitializing the whole
// camera for each one would be much slower and the sensor does not need it:
// initialize once and only call setExposure() per cell.
void adjustExposure(int exposure, int gain);

// Goes back to the JPEG config and RE-APPLIES the current photo profile
// (wb_mode, saturation, jpeg_quality, frame_size). It is ALWAYS called when a
// photometer measurement ends, success or failure, AND at the start of every
// photo+measurement cycle (do not rely on the happy path "remembering" to
// restore). Idempotent: calling it twice in a row within the same cycle does no
// harm, it is defense in two layers.
bool restoreJpegWithProfile(const protocol::PhotoProfile& profile);

// Discards 4 fixed frames (the margin validated on the bench) and re-validates
// fb->len==76800 && fb->format==GRAYSCALE before averaging. false if the frame
// is not the expected size (an adjustment can throw off the size the sensor delivers).
bool measureMean(float& mean, float& pctSaturated);

// The TOTAL light measurement: reconfigures to GRAYSCALE with fixed
// exposure/gain, measures ONCE and ALWAYS restores JPEG with the current
// profile when done, no matter what. It does NOT switch anything on or off: the
// lamp is driven by infrared, with no millisecond or brightness control, and it
// is slow to react, so the natural/artificial breakdown by flicker does not
// exist. What the sensor sees is the light that is there, with the lamp in
// whatever state it is. Returns false if the camera did not allow measuring;
// `total` stays NAN in that case, never a number that looks real.
bool measureTotalLight(int exposure, int gain,
                   const protocol::PhotoProfile& currentProfile, float& total);

}  // namespace photometer
