// ===========================================================================
// nvs_store.cpp — See nvs_store.h.
// ===========================================================================
#include "net/nvs_store.h"

#include <Arduino.h>
#include <Preferences.h>

#include "config/config.h"
#include "protocol/cadence.h"

namespace store {
namespace {

Preferences prefs;

// Preferences::getString(key, destination, capacity) does NOT touch
// `destination` if the key does not exist (per arduino-esp32's Preferences.cpp,
// getString() returns 0 without writing anything) -- so without this explicit
// zero, a missing key would leave stack garbage instead of an empty string.
void read(const char* key, char* destination, size_t capacity) {
  destination[0] = '\0';
  prefs.getString(key, destination, capacity);
  destination[capacity - 1] = '\0';   // belt and braces: never without a terminating null
}

}  // namespace

void begin() {
  prefs.begin("jardinero", false);
}

Credentials load() {
  Credentials c{};
  read("wifi_ssid", c.wifi_ssid, sizeof(c.wifi_ssid));
  read("wifi_pass", c.wifi_pass, sizeof(c.wifi_pass));
  read("dev_token", c.device_token, sizeof(c.device_token));
  read("pair_code", c.pairing_code, sizeof(c.pairing_code));
  read("mqtt_user", c.mqtt_user, sizeof(c.mqtt_user));
  read("mqtt_pass", c.mqtt_pass, sizeof(c.mqtt_pass));
  read("motivo", c.portal_reason, sizeof(c.portal_reason));

  c.interval_min = prefs.getUShort("interv_min", 0);

  // -1 (never saved) or the real value of the last calibration received.
  c.light_exposure   = prefs.getInt("light_exp", -1);
  c.light_gain       = prefs.getInt("light_gan", 0);
  c.light_brightness = (uint8_t)prefs.getUChar("light_bri", LIGHT_BRIGHTNESS_DEFAULT);

  c.camera_profile.discard_frames = prefs.getInt("cam_desc", 3);
  c.camera_profile.wb_mode        = prefs.getInt("cam_wb", 0);
  c.camera_profile.saturation     = prefs.getInt("cam_sat", 0);
  c.camera_profile.jpeg_quality   = prefs.getInt("cam_cal", 12);
  read("cam_fs", c.camera_profile.frame_size, sizeof(c.camera_profile.frame_size));
  if (c.camera_profile.frame_size[0] == '\0') {
    // First boot: nothing was ever saved, use the factory default instead of an
    // empty string (which camera.cpp would not know how to interpret).
    strncpy(c.camera_profile.frame_size, "SVGA", sizeof(c.camera_profile.frame_size) - 1);
  }
  return c;
}

bool loadNodeConfig(protocol::NodeConfig& c) {
  c = protocol::factoryConfig();
  protocol::NodeConfig loaded;
  if (prefs.getBytesLength("cfg_nodo") != sizeof(loaded)) return false;
  if (prefs.getBytes("cfg_nodo", &loaded, sizeof(loaded)) != sizeof(loaded)) return false;
  if (!protocol::configValid(loaded)) return false;
  c = loaded;
  return true;
}

bool saveNodeConfig(const protocol::NodeConfig& c) {
  protocol::NodeConfig current;
  if (prefs.getBytesLength("cfg_nodo") == sizeof(current) &&
      prefs.getBytes("cfg_nodo", &current, sizeof(current)) == sizeof(current) &&
      memcmp(&current, &c, sizeof(c)) == 0)
    return true;   // unchanged: no write cycle is spent
  return prefs.putBytes("cfg_nodo", &c, sizeof(c)) == sizeof(c);
}

void savePhotometer(int32_t exposure, int32_t gain, uint8_t brightness) {
  prefs.putInt("light_exp", exposure);
  prefs.putInt("light_gan", gain);
  prefs.putUChar("light_bri", brightness);
}

bool saveInterval(uint16_t minutes) {
  if (!protocol::cadence::intervalValid(minutes)) return false;
  if (prefs.getUShort("interv_min", 0) == minutes) return true;   // unchanged: no flash wear
  return prefs.putUShort("interv_min", minutes) == sizeof(uint16_t);
}

void savePhotoProfile(const protocol::PhotoProfile& profile) {
  prefs.putInt("cam_desc", profile.discard_frames);
  prefs.putInt("cam_wb",   profile.wb_mode);
  prefs.putInt("cam_sat",  profile.saturation);
  prefs.putInt("cam_cal",  profile.jpeg_quality);
  prefs.putString("cam_fs", profile.frame_size);
}

void saveWifi(const char* ssid, const char* pass) {
  prefs.putString("wifi_ssid", ssid);
  prefs.putString("wifi_pass", pass);
}

void savePairingCode(const char* pairing_code) {
  prefs.putString("pair_code", pairing_code);
}

void saveDeviceToken(const char* token) {
  prefs.putString("dev_token", token);
}

void saveMqtt(const char* user, const char* pass) {
  prefs.putString("mqtt_user", user);
  prefs.putString("mqtt_pass", pass);
}

void savePortalReason(const char* reason) {
  prefs.putString("motivo", reason);
}

void clearWifi() {
  prefs.putString("wifi_ssid", "");
  prefs.putString("wifi_pass", "");
}

void clearPairingCode() {
  prefs.putString("pair_code", "");
}

}  // namespace store
