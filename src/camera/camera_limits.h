// ===========================================================================
// camera_limits.h — Limits of the image contract
//
// Pure logic, without Arduino.h or esp_camera.h: it compiles and is tested on
// the desktop with `pio test -e native`, like protocol/ and
// sensors/calibration.cpp. camera.cpp includes this file so as not to duplicate
// the numbers in two places — if the contract changes, it is changed here once.
// ===========================================================================
#pragma once

#include <stddef.h>

namespace camera {

// Maximum decoded JPEG the AI gateway can process: above it, the backend
// answers 413 PAYLOAD_TOO_LARGE and writes NO row, not even the metrics. The
// real frames from this board (SVGA, 21-27 kB) fit with room to spare; the
// limit is for complicated scenes that weigh more than usual.
constexpr size_t JPEG_MAX_BYTES = 64 * 1024;

// What a JPEG of up to JPEG_MAX_BYTES takes in base64: 4 characters for every
// 3 input bytes, rounded up, plus 1 for the final null that the firmware adds
// after encoding (mbedtls_base64_encode does not write it). ~87 KB for a 64 KB
// JPEG.
constexpr size_t BASE64_MAX_BYTES = (JPEG_MAX_BYTES + 2) / 3 * 4 + 1;

// Complete JSON body of /readings with an image: the backend's JSON body
// limit is 128 KB. Metadata + image_b64 must fit in it together.
constexpr size_t JSON_BODY_MAX_BYTES = 128 * 1024;

// Does this JPEG fit under the contract's limit? Zero is not a valid JPEG.
// Sending the reading WITHOUT an image is preferable to the backend rejecting
// it ENTIRELY with 413: a reading without a photo is worth something, a lost
// reading is not.
constexpr bool jpegFits(size_t bytesJpeg) {
  return bytesJpeg > 0 && bytesJpeg <= JPEG_MAX_BYTES;
}

// Exact size a JPEG of `bytesJpeg` bytes will take in base64, WITHOUT the
// final null (it is what mbedtls_base64_encode returns in `olen`).
constexpr size_t base64Length(size_t bytesJpeg) {
  return (bytesJpeg + 2) / 3 * 4;
}

}  // namespace camera
