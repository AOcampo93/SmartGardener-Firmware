// ===========================================================================
// net/ota_client.h — The rest of the OTA client: download, SHA-256, Update.h.
//
// It includes Arduino.h, Update.h and esp_ota_ops.h on purpose: it is NOT built
// in `pio test -e native` (the part that is tested that way lives in
// net/ota_version.h, separated precisely for this reason).
//
// The FOUR protections of the OTA design are spread out like this:
//   1. verifyRollbackLater() — extern "C" in main.cpp (a weak symbol of the
//      core).
//   2. otaAllowed() — main.cpp, BEFORE calling startOta().
//   3. isNewerVersion() (ota::compareVersion) — main.cpp, before calling.
//   4. There is NO boot counter: it is replaced by the 15-minute esp_timer
//      armed on the first line of setup() (main.cpp) plus the renewable 180 s
//      window on the first line of loop() — neither lives here, because they
//      belong to the BOOT of the new image, not to the download of the next
//      one.
// This function only does the download itself, and repeats the PENDING_VERIFY
// check right before Update.begin() as defense in depth (main.cpp already did
// it before calling).
// ===========================================================================
#pragma once

namespace ota {

// Downloads `url` by streaming (blocks of up to 4096 B, net/http_client.h),
// computes its SHA-256 on the fly with mbedtls (Update.h only provides MD5) and
// compares it against `sha256Hex` BEFORE Update.end() — if it does not match, or
// if the OTA_MAX_TIME_MS deadline runs out, or if Update.write() fails, it
// aborts (Update.abort()) and does NOT restart: the current, already confirmed
// image keeps running. Switching off the light and closing any pending light ACK
// is done by the caller (main.cpp), BEFORE invoking this function — during the
// download nobody runs network::mqtt::update() or arms::light::update() again
// until loop() regains control.
//
// If everything verifies, it calls Update.end(true) and ESP.restart() — it does
// not return. The bootloader boots the new image as PENDING_VERIFY; the real
// confirmation is up to main.cpp::handshake() after the first recognized
// /hello.
bool startOta(const char* url, const char* version, const char* sha256Hex,
                const char* deviceToken);

}  // namespace ota
