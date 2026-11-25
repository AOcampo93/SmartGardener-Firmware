// ===========================================================================
// nvs_store.h — What the node remembers after power-off: WiFi, device_token and
// the MQTT credentials (the "configuration portal without a cable").
//
// It lives in NVS (flash), through Arduino-ESP32's `Preferences`. A single
// namespace of its own ("jardinero") so as not to trample anything of the
// system or of other libraries that also use NVS.
//
// It includes Arduino.h on purpose (Preferences belongs to the framework): it is
// not built in `pio test -e native`, like wifi_mgr.h / mqtt_client.h.
//
// What is stored and why:
//   - wifi_ssid / wifi_pass — without this the portal is pointless: it is the
//     reason this exists. If they are empty, the node enters portal mode
//     (main.cpp).
//   - device_token — the redemption of the pairing_code only happens ONCE;
//     storing it here is what avoids repeating it on every boot ("the node saves
//     it in NVS and never sends the pairing_code again").
//   - pairing_code — it lives here ONLY transiently: the portal writes it, and
//     the first /hello consumes it (with success or with PAIRING_CODE_INVALID)
//     and clears it with clearPairingCode(). It is deliberately never resent,
//     and it does not outlive what is necessary.
//   - mqtt_user / mqtt_pass — a slot for the MQTT broker credentials. Per-device
//     MQTT credentials may not be provisioned by the backend: they only arrive
//     here if secrets.h carries them in development (main.cpp copies them to NVS
//     with saveMqtt() so the rest of the node always reads from a single
//     place). The slot is ready for the day there is a real way to provision
//     them without secrets.h.
//   - portal_reason — why the node went back to the portal the LAST time (or ""
//     if it never failed, or if the pairing already succeeded). It lives here
//     for the same reason as pairing_code: the node reboots between the moment
//     of the failure and the moment the portal is shown again, so only
//     something that survives the reboot can reach portal.cpp. It is a short
//     `code` from the closed vocabulary of *_REASON below, NEVER the final
//     user-facing sentence — portal.cpp decides that, the only place that shows
//     it, just as the backend itself always branches on `code` and never on
//     text. It is cleared as soon as the pairing succeeds (main.cpp, the
//     PAIRED/TOKEN_DELIVERED branches of handshake()): an old warning hanging
//     on a new screen confuses more than it helps.
// ===========================================================================
#pragma once

#include "protocol/control.h"
#include "protocol/protocol.h"

namespace store {

struct Credentials {
  char wifi_ssid[33];
  char wifi_pass[65];
  char device_token[protocol::MAX_DEVICE_TOKEN];
  char pairing_code[24];
  char mqtt_user[33];
  char mqtt_pass[65];
  char portal_reason[32];

  // --- What the server adjusts and the node must remember across boots ---
  // light_exposure of -1 is the "not calibrated" sentinel: 0 would be a real,
  // absurd exposure value (the valid range is 10-800), so it does not work as
  // "absent". light_gain only makes sense if light_exposure >= 0.
  // The current read interval (min) received from the server; 0 = never saved.
  uint16_t interval_min;

  int32_t light_exposure;
  int32_t light_gain;
  uint8_t light_brightness;              // 10-100, default 60 if never saved
  protocol::PhotoProfile camera_profile;  // factory default if never saved
};

// CLOSED vocabulary of reasons why the node may have returned to the portal (see
// the comment on portal_reason above, and portal.cpp::warningForReason()). The
// string values are stored in NVS and compared in portal.cpp.
constexpr const char* CODE_REJECTED_REASON      = "codigo_rechazado";
constexpr const char* NETWORK_NOT_FOUND_REASON     = "red_no_encontrada";
constexpr const char* WRONG_PASSWORD_REASON      = "clave_incorrecta";
constexpr const char* SERVER_UNREACHABLE_REASON = "servidor_inalcanzable";

// Opens the NVS namespace. Call ONCE, before any other function of this module
// (main.cpp does it right after computing the device_id).
void begin();

// Reads everything stored. Fields with no value stay as an empty string — it is
// the caller's responsibility to decide what "empty" means (e.g. empty wifi_ssid
// = no credentials = portal time).
Credentials load();

void saveWifi(const char* ssid, const char* pass);
void savePairingCode(const char* pairing_code);   // "" clears it
void saveDeviceToken(const char* token);
void saveMqtt(const char* user, const char* pass);

// Persists the current photometer setting and the light brightness. `exposure`
// of -1 stores the "not calibrated" sentinel — main.cpp calls it every time
// /hello or /readings bring a value different from the one already held, so that
// it survives a reboot without depending on the backend repeating it on every
// boot.
void savePhotometer(int32_t exposure, int32_t gain, uint8_t brightness);

// Persists the current read interval (min) so that a reboot does not go back to
// the factory 30 min. It only writes if it changed (flash has limited write
// cycles). Returns true if the value ended up stored (whether it already was or
// not). Outside 1..2880 it stores nothing and returns false.
bool saveInterval(uint16_t minutes);

// Persists the current photo profile, same criterion as above.
void savePhotoProfile(const protocol::PhotoProfile& profile);
// Stores one of the *_REASON values above (or "" to clear it -- call with "" as
// soon as the pairing succeeds, see the comment on portal_reason).
void savePortalReason(const char* reason);

// The configuration the server sends via `ctl_cmd config` (per-arm limits,
// probe calibration, lamp parameters) and its `config_version`. A blob with a
// `magic`; `loadNodeConfig` returns false (and leaves `c` at factory defaults,
// version 0) if there is nothing, it is not in this format or it fails
// `protocol::configValid` (NVS is just another input: it is never applied
// without revalidating).
bool loadNodeConfig(protocol::NodeConfig& c);
// Only writes if it changed (flash has limited write cycles). Returns false if it could not be stored.
bool saveNodeConfig(const protocol::NodeConfig& c);

// Clears ONLY the WiFi — what main.cpp calls when ui::button::heldCompleted()
// returns true (a button held for 10 s: see ui/button.h): it keeps the
// device_token, so an already-paired node that only changes network does not
// need a new pairing_code, only to go through the portal again.
void clearWifi();

// Clears ONLY the pairing_code — what handshake() (main.cpp) uses when the
// backend answers PAIRING_CODE_INVALID: there is no point retrying a burned or
// expired code, but neither is there in leaving the node waiting for one that
// will never arrive on its own.
void clearPairingCode();

}  // namespace store
