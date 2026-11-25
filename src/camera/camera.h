// ===========================================================================
// camera.h — The OV3660 camera of the node: capture -> base64 JPEG.
//
// Pin and sensor configuration is the one VALIDATED on the board: SVGA
// (800x600), JPEG frames of 21-27 kB. It is not reinvented here.
//
// The base64 encoding goes into a buffer reserved in PSRAM, never on the stack
// or in the internal heap (internal RAM is small and is shared by WiFi,
// HTTPClient and the rest of the firmware).
//
// WARNING: the plant photo must be taken with the grow light OFF, or it comes
// out with a color cast and the AI sees a magenta plant. The light is wired
// and in use (arms::light): switching it off does NOT live in here, but in
// whoever orchestrates the reading cycle (main.cpp::measure()), because that
// is the only layer that knows whether a REAL `light on` order is in progress
// (in which case the photo is deliberately taken with the light on) —
// camera.cpp neither has nor needs that information.
//
// WARNING: coordination with `sensors/light.cpp`: that file uses the camera
// itself as a photometer (GRAYSCALE), so it shares the `esp_camera` driver with
// this module. Changing the pixel format on the fly (JPEG <-> GRAYSCALE)
// requires esp_camera_deinit()+init() or sensor_t::set_pixformat() — not a
// second, concurrent esp_camera_init(). The photometer (camera/photometer.h)
// is the one that must respect this module's state, not the other way round.
// ===========================================================================
#pragma once

#include <stddef.h>

#include "camera/camera_limits.h"

namespace camera {

// Initializes the OV3660 with the validated configuration. Returns whether the
// sensor responded: this is what the self-test honestly declares in
// `/api/device/capabilities` — "installed: true, ok: true" is not claimed
// without having checked anything.
bool begin();

// Did the camera respond in begin()? It does not probe the hardware again.
bool available();

// Discards `n` JPEG frames without using them: the sensor needs to settle after
// the profile is reconfigured or the scene lighting changes, with AWB/AEC on
// automatic — unlike the photometer's discard (camera/photometer.h), which
// runs with fixed exposure. It does nothing if the camera did not respond.
void discardFrames(int n);

// Captures a JPEG frame and encodes it as base64 WITHOUT the
// `data:image/jpeg;base64,` prefix (it would be 23 bytes of a tight budget).
// The camera framebuffer is ALWAYS released before returning control, success
// or not — otherwise the camera runs out of free buffers and the next capture fails.
//
// Returns nullptr — and the reading must carry on WITHOUT an image — if:
//   · the camera never responded in begin(),
//   · esp_camera_fb_get() delivers no frame,
//   · the JPEG exceeds JPEG_MAX_BYTES: a complicated scene weighs more than
//     usual, and a reading without a photo is preferable to the backend
//     rejecting it ENTIRELY with 413,
//   · there is no free PSRAM for the output buffer.
//
// The returned pointer refers to a static buffer reserved in PSRAM the first
// time it is needed and reused on every capture: valid until the next call to
// captureBase64(), it must not be freed.
const char* captureBase64(size_t& length);

}  // namespace camera
