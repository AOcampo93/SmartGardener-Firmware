// ===========================================================================
// camera/photometer.cpp — See photometer.h.
// ===========================================================================
#include "camera/photometer.h"

#include <Arduino.h>
#include <esp_camera.h>
#include <esp_log.h>
#include <string.h>

#include "config/pins_prod.h"

namespace photometer {
namespace {

// GRAYSCALE QVGA (320x240x1 byte): the format validated on the bench. QQVGA
// requires a rescaling that the OV3660's non-JPEG path does not always do well.
constexpr int    QVGA_WIDTH = 320;
constexpr int    QVGA_HEIGHT  = 240;
constexpr size_t QVGA_BYTES = (size_t)QVGA_WIDTH * QVGA_HEIGHT;

// Frames discarded after ANY change of setting (exposure, gain): the sensor
// takes time to settle. Validated on the bench; do not change it without
// repeating that validation.
constexpr int DISCARD_FRAMES = 4;

// --- Silence the camera driver's log AT RUN TIME -------------------------
// This is not cosmetic: when the frame is not the expected size, cam_hal calls
// ESP_LOGx from `cam_task`, whose stack is 4 KB; the vprintf inside overflows
// it -> Guru Meditation. -DCORE_DEBUG_LEVEL does not help: the driver comes
// precompiled in esp32-arduino-libs with the ESP_LOGx calls already inside the
// binary. Only raising the tag's level at runtime stops it.
void silenceCameraLog() {
  esp_log_level_set("cam_hal",   ESP_LOG_NONE);
  esp_log_level_set("s3 ll_cam", ESP_LOG_NONE);
  esp_log_level_set("camera",    ESP_LOG_NONE);
  esp_log_level_set("sccb",      ESP_LOG_NONE);
  esp_log_level_set("ov3660",    ESP_LOG_NONE);
}

// Only the MINIMUM indispensable is touched: an earlier version also disabled
// raw_gma/lenc/bpc/wpc/brightness/contrast, and that threw off the OV3660's
// pipeline.
void setExposure(int exposure, int gain) {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  s->set_exposure_ctrl(s, 0);   // AEC OFF  <- without this the measurement is worthless
  s->set_gain_ctrl(s, 0);       // AGC OFF  <- same
  s->set_aec2(s, 0);            // the DSP's AEC off too
  s->set_whitebal(s, 0);        // AWB OFF: so it does not reinterpret the color
  s->set_awb_gain(s, 0);
  s->set_aec_value(s, exposure);
  s->set_agc_gain(s, gain);
}

// Checks that the sensor REALLY delivers GRAYSCALE QVGA (76 800 bytes).
// esp_camera_init() returning OK is not enough: up to 3 frames are checked.
bool validateGrayscaleFormat() {
  for (int i = 0; i < 3; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(80); continue; }
    const bool ok = (fb->len == QVGA_BYTES && fb->format == PIXFORMAT_GRAYSCALE);
    esp_camera_fb_return(fb);
    if (ok) return true;
    delay(80);
  }
  return false;
}

// "QVGA"|"VGA"|"SVGA" -> framesize_t. Any value it does not recognize
// (it should not get here: parseHelloResponse already validates it) falls back
// to SVGA, the factory default — never a made-up size.
framesize_t frameSizeFromString(const char* string) {
  if (string && strcmp(string, "QVGA") == 0) return FRAMESIZE_QVGA;
  if (string && strcmp(string, "VGA") == 0)  return FRAMESIZE_VGA;
  return FRAMESIZE_SVGA;
}

// Fills in the pins: same block as camera.cpp — it is a hardware fact
// (pins_prod.h), not logic worth factoring out between two modules that are
// deliberately kept apart (one only JPEG, this one only photometer).
void fillPins(camera_config_t& c) {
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
}

}  // namespace

void adjustExposure(int exposure, int gain) { setExposure(exposure, gain); }

bool reconfigureGrayscale(int exposure, int gain) {
  esp_camera_deinit();   // releases the JPEG framebuffer before reconfiguring

  camera_config_t c = {};
  fillPins(c);
  c.pixel_format = PIXFORMAT_GRAYSCALE;
  c.frame_size   = FRAMESIZE_QVGA;
  // fb_count 2 + GRAB_LATEST: more stable in non-JPEG and ensures the
  // measurement comes from the most recent frame, not an old one in the queue.
  c.fb_count     = 2;
  c.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode    = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&c) != ESP_OK) return false;

  silenceCameraLog();
  setExposure(exposure, gain);
  return validateGrayscaleFormat();
}

bool restoreJpegWithProfile(const protocol::PhotoProfile& profile) {
  esp_camera_deinit();

  camera_config_t c = {};
  fillPins(c);
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = frameSizeFromString(profile.frame_size);
  c.jpeg_quality = (uint8_t)profile.jpeg_quality;
  c.fb_count     = 1;
  c.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  const bool ok = (esp_camera_init(&c) == ESP_OK);
  if (!ok) {
    Serial.println("[photometer] restoreJpegWithProfile(): esp_camera_init() failed.");
    return false;
  }

  // wb_mode/saturation: belt and braces on top of what the init config already
  // sets. set_wb_mode() only has an effect with white balance enabled (standard
  // pattern of the esp32-camera driver: set_whitebal(1) + set_wb_mode).
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_whitebal(s, 1);
    s->set_wb_mode(s, profile.wb_mode);
    s->set_saturation(s, profile.saturation);
    s->set_quality(s, (int)profile.jpeg_quality);
  }
  return true;
}

bool measureMean(float& mean, float& pctSaturated) {
  mean = pctSaturated = NAN;

  for (int i = 0; i < DISCARD_FRAMES; i++) {
    camera_fb_t* f = esp_camera_fb_get();
    if (f) esp_camera_fb_return(f);
    delay(40);
  }

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;

  // ALWAYS re-validate: an adjustment can throw off the size the sensor
  // delivers, and then the mean would be computed over incomplete data (the
  // failure that used to bring the board down before this check).
  if (fb->len != QVGA_BYTES || fb->format != PIXFORMAT_GRAYSCALE) {
    esp_camera_fb_return(fb);
    return false;
  }

  uint64_t sum = 0;
  uint32_t saturated = 0;
  for (size_t i = 0; i < fb->len; i++) {
    const uint8_t v = fb->buf[i];
    sum += v;
    if (v >= 254) saturated++;
  }
  const size_t samples = fb->len;
  esp_camera_fb_return(fb);

  mean       = (float)sum / (float)samples;
  pctSaturated = 100.0f * (float)saturated / (float)samples;
  return true;
}

bool measureTotalLight(int exposure, int gain,
                   const protocol::PhotoProfile& currentProfile, float& total) {
  total = NAN;

  bool success = reconfigureGrayscale(exposure, gain);
  if (success) {
    float mean = 0.0f, pctIgnored = 0.0f;
    success = measureMean(mean, pctIgnored);
    if (success) total = mean;
  }

  // ALWAYS, no matter what: this function guarantees the camera is never left
  // in GRAYSCALE mode.
  restoreJpegWithProfile(currentProfile);
  return success;
}

}  // namespace photometer
