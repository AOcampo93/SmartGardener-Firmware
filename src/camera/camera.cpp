// ===========================================================================
// camera.cpp — See camera.h.
// ===========================================================================
#include "camera/camera.h"

#include <Arduino.h>
#include <esp_camera.h>
#include <esp_heap_caps.h>
#include <mbedtls/base64.h>

#include "config/config.h"
#include "config/pins_prod.h"

namespace camera {
namespace {

bool cameraReady = false;

// Output buffer for the base64, in PSRAM. It is reserved only once (first
// capture) and reused afterwards: requesting and freeing 87 KB of PSRAM on
// every reading would needlessly fragment the external heap.
uint8_t* bufferB64 = nullptr;

bool ensureBuffer() {
  if (bufferB64) return true;
  bufferB64 = (uint8_t*)heap_caps_malloc(BASE64_MAX_BYTES, MALLOC_CAP_SPIRAM);
  if (!bufferB64) {
    Serial.printf("[camera] no PSRAM for the base64 buffer (%u bytes).\n",
                  (unsigned)BASE64_MAX_BYTES);
    return false;
  }
  return true;
}

}  // namespace

bool begin() {
  // Pinout and sensor settings are the configuration validated on this board
  // (SVGA JPEG); they are not reinvented here.
  camera_config_t c = {};
  c.pin_pwdn      = PWDN_GPIO_NUM;
  c.pin_reset     = RESET_GPIO_NUM;
  c.pin_xclk      = XCLK_GPIO_NUM;
  c.pin_sccb_sda  = SIOD_GPIO_NUM;
  c.pin_sccb_scl  = SIOC_GPIO_NUM;
  c.pin_d7        = Y9_GPIO_NUM;
  c.pin_d6        = Y8_GPIO_NUM;
  c.pin_d5        = Y7_GPIO_NUM;
  c.pin_d4        = Y6_GPIO_NUM;
  c.pin_d3        = Y5_GPIO_NUM;
  c.pin_d2        = Y4_GPIO_NUM;
  c.pin_d1        = Y3_GPIO_NUM;
  c.pin_d0        = Y2_GPIO_NUM;
  c.pin_vsync     = VSYNC_GPIO_NUM;
  c.pin_href      = HREF_GPIO_NUM;
  c.pin_pclk      = PCLK_GPIO_NUM;
  c.xclk_freq_hz  = 20000000;
  c.ledc_timer    = LEDC_TIMER_0;
  c.ledc_channel  = LEDC_CHANNEL_0;
  c.pixel_format  = PIXFORMAT_JPEG;
  // SVGA 800x600: the 21-27 kB measured on the bench, far below
  // JPEG_MAX_BYTES (64 kB). Without PSRAM it falls back to QQVGA/DRAM — it
  // should not happen on a board with PSRAM, but this way boot does not hang
  // if it ever fails.
  c.frame_size    = psramFound() ? FRAMESIZE_SVGA : FRAMESIZE_QQVGA;
  c.jpeg_quality  = CAMERA_JPEG_QUALITY;
  c.fb_count      = 1;
  c.fb_location   = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode     = CAMERA_GRAB_WHEN_EMPTY;

  const esp_err_t err = esp_camera_init(&c);
  cameraReady = (err == ESP_OK);
  if (!cameraReady) {
    Serial.printf("[camera] init failed: 0x%x %s\n", err, esp_err_to_name(err));
  }
  return cameraReady;
}

bool available() { return cameraReady; }

void discardFrames(int n) {
  if (!cameraReady) return;
  for (int i = 0; i < n; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }
}

const char* captureBase64(size_t& length) {
  length = 0;
  if (!cameraReady) return nullptr;
  if (!ensureBuffer()) return nullptr;

  // Switching the light off before capturing lives in whoever orchestrates the
  // cycle (main.cpp::measure()), not here: see the big comment in camera.h for why.

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("[camera] esp_camera_fb_get() returned NULL.");
    return nullptr;
  }

  if (fb->format != PIXFORMAT_JPEG || fb->len == 0) {
    Serial.println("[camera] the frame is not a valid JPEG.");
    esp_camera_fb_return(fb);
    return nullptr;
  }

  if (!jpegFits(fb->len)) {
    // Complicated scene: it does not fit in the image budget.
    // Better to send the reading WITHOUT a photo than lose it entirely with a 413.
    Serial.printf("[camera] JPEG of %u bytes exceeds the %u limit; the image is omitted.\n",
                  (unsigned)fb->len, (unsigned)JPEG_MAX_BYTES);
    esp_camera_fb_return(fb);
    return nullptr;
  }

  size_t written = 0;
  const int err = mbedtls_base64_encode(bufferB64, BASE64_MAX_BYTES, &written,
                                        fb->buf, fb->len);

  // The framebuffer is ALWAYS released here, success or not: otherwise the
  // camera runs out of free buffers and the next capture fails.
  esp_camera_fb_return(fb);

  if (err != 0) {
    Serial.printf("[camera] mbedtls_base64_encode failed (%d).\n", err);
    return nullptr;
  }

  bufferB64[written] = '\0';
  length = written;
  return (const char*)bufferB64;
}

}  // namespace camera
