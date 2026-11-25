// ===========================================================================
// ota_version.h — The PURE part of the OTA client: comparing versions and
// deciding whether an unconfirmed image keeps waiting or must be rolled back.
//
// No Arduino.h, no Update.h, no esp_ota_ops.h on purpose: `startOta()`
// (net/ota_client.h) DOES need that trio and does not build under
// `platform = native`, so the logic that really needs automated testing —
// comparing "a.b.c" and deciding when to roll back — lives separately, in a file
// that does go into `[env:native]` (platformio.ini).
//
// There is NO boot counter in NVS. The real bootloader (the framework's own
// `esp_flash_partitions.h`) only gives ONE grace boot to a PENDING_VERIFY image
// — any reboot before confirming it aborts it on its own — so counting boots
// here on top would never exceed 1: it would be dead code that only appears to
// protect.
// ===========================================================================
#pragma once

#include <stdint.h>

namespace ota {

// Compares "a.b.c" against "d.e.f" component by component, numerically: a
// string comparison would say "0.9.0" > "0.10.0" (the character '9' outweighs
// '1'), and that would reject a real update as "older".
// A missing or non-numeric component is read as 0 (same criterion as sscanf: it
// does not fill in what it cannot read).
// Returns <0 if a<b, 0 if equal, >0 if a>b.
int compareVersion(const char* a, const char* b);

// Confirmation state machine, with time injected (never millis() inside): so it
// can be tested on a computer without really waiting 15 minutes.
//
// KEEP_WAITING: do nothing yet. REVERT: call
// esp_ota_mark_app_invalid_rollback_and_reboot() — it does not return, the
// bootloader boots the previous image on its own. This function does not decide
// CONFIRM: the real confirmation only happens after a /hello with
// recognized:true and the new version (main.cpp::handshake()), never by the mere
// passage of time — the enum declares it so that the whole state is documented
// in a single place, even though this path never returns it.
enum class OtaState { KEEP_WAITING, CONFIRM, REVERT };

// `msSinceStartup`: wall clock since this PENDING_VERIFY image booted.
// `msSinceLastReadableResponse`: how long ago /hello last returned something
// INTERPRETABLE (a 2xx or a recognized `code`, never total silence) — the same
// criterion `consecutiveHandshakeNoServerAttempts` (main.cpp) already uses to
// avoid confusing "the backend is slow to come up after a deployment" with "the
// firmware cannot reach anything".
//
// Two independent limits, and both roll back:
//   - the renewable one (OTA_CONFIRM_DEADLINE_MS, 180 s): restarted with every
//     readable response — it is the one that catches "cannot reach anything".
//   - the absolute one (OTA_CONFIRM_DEADLINE_MAX_MS, 900 s): NEVER renewed —
//     it protects against a /hello that always answers something readable but
//     never `recognized:true` with the new version. On the real node this
//     ceiling is enforced by an independent `esp_timer` armed in `setup()`
//     (because `loop()` might never turn again); that this function also checks
//     it is a cheap second layer, not a substitute for that timer.
OtaState confirmOta(uint32_t msSinceStartup, uint32_t msSinceLastReadableResponse);

}  // namespace ota
