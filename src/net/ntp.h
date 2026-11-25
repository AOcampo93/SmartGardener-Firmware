// ===========================================================================
// ntp.h — The node's clock via NTP.
//
// Why this is not optional: TLS validates the server certificate against its
// validity dates (notBefore/notAfter, see config/root_ca_isrg_x1.h), and the
// ESP32 has no battery-backed RTC -- at boot, time(nullptr) is close to 0
// (1970). Without a time that validation fails hopelessly, unless it is
// disabled with setInsecure() -- which would defeat the point of using TLS.
// That is why the first POST to /hello cannot be attempted until this module
// confirms a synchronized time, not just a connected WiFi.
//
// Incidentally, this is also what lifts `ts_device` (protocol.h) off the fixed
// 0 that always sent `null`. It remains informational, never authoritative: the
// time axis of the whole series is the `received_at` the server sets, not this.
//
// Pattern (configTime + sanity poll) with a retry added, because the NTP packet
// travels over UDP without acknowledgement and the link measured on this board
// loses 1 in 4 (see net/http_client.cpp).
//
// It includes Arduino.h on purpose (time.h + configTime belong to the
// framework): it is not built in `pio test -e native`.
// ===========================================================================
#pragma once

#include <stdint.h>

namespace network {
namespace ntp {

// Starts the synchronization (configTime, pure UTC -- gmtOffset_sec=0,
// daylightOffset_sec=0: ts_device is a UTC epoch and TLS validates in UTC, there
// is no time zone to apply anywhere on the node). Call ONCE, as soon as there is
// WiFi for the first time. It does not block: the framework's own SNTP does the
// work in the background; synced()/update() are the ones that check and retry.
void begin();

// Has the clock passed a sanity date? If not, NTP has not answered yet -- false
// is not "no time forever", it is "not yet". The caller (main.cpp) must not
// attempt HANDSHAKE/SELF_TEST/MONITORING (all of which speak HTTPS) until this
// is true.
bool synced();

// Call on every loop() iteration while `!synced()`. If plenty of time has
// passed without a response, it retries configTime() itself: a single attempt
// and crossing your fingers is not enough on a link that loses packets.
void update();

// Current UTC epoch if the clock is set; 0 if not -- same contract as
// protocol::Reading::ts_device (0 is serialized as `null`).
uint32_t epoch();

}  // namespace ntp
}  // namespace network
