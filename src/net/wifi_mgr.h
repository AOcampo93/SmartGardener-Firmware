// ===========================================================================
// wifi_mgr.h — The node's WiFi connection: retries that do not block and do not
// hammer the router (the CONNECT_WIFI state).
//
// It includes Arduino.h on purpose: WiFi is hardware, so this is NOT built in
// `pio test -e native` (the build_src_filter of [env:native] does not include
// net/).
// ===========================================================================
#pragma once

namespace network {

// Starts the connection (WiFi.mode + the first WiFi.begin with `ssid`/`pass`) and
// disables the radio's modem-sleep: it is the most probable cause of the latency
// and packet loss measured on the link, and attacking it at the source reduces
// how much the HTTP timeouts/retries have to absorb. Call ONCE at BOOT. It does
// not block.
//
// `ssid`/`pass` arrive at runtime (NVS or secrets.h, resolved in main.cpp -- see
// net/nvs_store.h) because the same binary serves the whole fleet and each node
// lives on a different network; they are no longer a fixed `#define`.
void begin(const char* ssid, const char* pass);

// Must be called on every loop() iteration, unconditionally. If there is no
// connection, it retries when due according to the WIFI_BACKOFF_MS table in
// config.h with +-20% jitter (without it, a neighborhood power cut synchronizes
// the retries of the whole fleet). If already connected, it does nothing here:
// the drop is detected by itself because connected() starts returning false and
// the backoff resumes. It never blocks loop().
//
// NOTE: this is NOT the only thing that triggers retries. networkNotFound() and
// wrongPassword() (below) are computed separately, in a WiFi.onEvent() handler
// that wifi_mgr.cpp registers in begin() -- see the big comment there for why
// (in short: sampling WiFi.status() on each pass of this backoff arrives too
// late, the data is lost).
void update();

// Is there an IP assigned right now? It is the only thing main.cpp needs to ask
// to decide whether it makes sense to try talking to the backend.
bool connected();

// true when the last several CONSECUTIVE attempts ended with
// WIFI_REASON_NO_AP_FOUND -- the ESP32 scanned and the saved network is,
// literally, not there (not a slow router or a bad password: an SSID that does
// not exist). It is the real case that left a deployed node retrying
// "NO_AP_FOUND" forever with nobody watching the LED able to tell it from
// "connecting" -- main.cpp uses this to go back to the portal instead of
// retrying endlessly (see the comment in wifi_mgr.cpp for the threshold).
bool networkNotFound();

// true when the last CONSECUTIVE attempts ended with WIFI_REASON_AUTH_FAIL --
// the disconnect reason (not the WiFi.status() derived from it) that Espressif's
// own driver reserves for "the WPA handshake with this credential cannot
// complete" after insisting on its own internally (see wifi_mgr.cpp,
// onDisconnect(), with the core code in front). It is the closest signal to an
// explicit WL_WRONG_PASSWORD that this framework offers. The only remaining doubt
// -- hence "several in a row" and not "just one" -- is the remote possibility of
// an odd access point reporting it for another cause; see the threshold in
// wifi_mgr.cpp for how many are needed and why that number is enough.
bool wrongPassword();

}  // namespace network
