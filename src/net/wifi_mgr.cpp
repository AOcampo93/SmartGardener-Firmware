// ===========================================================================
// wifi_mgr.cpp — See wifi_mgr.h.
// ===========================================================================
#include "net/wifi_mgr.h"

#include <Arduino.h>
#include <WiFi.h>
#include <string.h>

#include "config/config.h"

namespace network {
namespace {

size_t   backoffIndex  = 0;      // which step of WIFI_BACKOFF_MS is due
uint32_t nextAttempt = 0;      // millis() at which a retry may happen

// How many CONSECUTIVE retries ended in WL_NO_SSID_AVAIL. Unlike
// consecutiveWrongPasswordAttempts_ (see below, and onDisconnect() for why), this
// one IS still sampled with WiFi.status() once per backoff retry (when it is time
// to launch the next one, not on every loop() iteration): it does not need to
// change because WIFI_REASON_NO_AP_FOUND does not suffer from the problem that
// motivated the event handler -- the driver reports it the same way on EVERY
// attempt for an SSID that really does not exist (it is never interleaved with
// another reason, because the WPA handshake from which the ambiguous reasons
// come never even starts), so sampling it once per backoff step does not lose
// the data. Changing its cadence would also have shrunk the ~53 s margin that
// this counter deliberately gives against a router that is rebooting (see
// NO_NETWORK_ATTEMPTS_LIMIT, below).
size_t consecutiveNoNetworkAttempts_ = 0;

// How many CONSECUTIVE retries ended in a WIFI_REASON_AUTH_FAIL disconnect
// reason -- but counted IN THE REAL EVENT (WiFi.onEvent(), see onDisconnect()
// below), NOT by sampling WiFi.status() here. `volatile` because onDisconnect()
// runs in the WiFi event task (another FreeRTOS task, not loop()'s) and writes
// this while update() (below) reads it from the main task -- the same reason
// portal.cpp marks `volatile bool savePending`.
volatile size_t consecutiveWrongPasswordAttempts_ = 0;

// The two counters above are mutually exclusive BY CONSTRUCTION, not by mutual
// supervision: WIFI_REASON_NO_AP_FOUND can only happen if the SSID does not show
// up in the scan (the WPA handshake is never even attempted), and
// WIFI_REASON_AUTH_FAIL can only happen if the SSID DID show up and the
// association got as far as that handshake. A single connection attempt cannot
// end in both, so each counter lives its own life and only a success
// (connected(), in update()) resets both to 0.
bool networkNotFound_ = false;
volatile bool wrongPassword_ = false;

// Threshold for consecutiveNoNetworkAttempts_ (above). Counting 5 CONSECUTIVE
// failures with this backoff table (the Nth consecutive failure is detected after
// only N-1 waits from the table: the first attempt is launched by begin() without
// waiting, and each pass through update() looks at the result of the PREVIOUS
// attempt before launching the next) only consumes 1+2+5+15 = 23 s of real
// waiting and never reaches the 30 s step of the table -- a lot less margin than
// "5 retries with this table" suggests. For the real margin to be what was
// intended (going through all 5 steps -- 1+2+5+15+30 = 53 s -- before giving up,
// so as not to confuse a simple network blip, e.g. a rebooting router, with "this
// network does not exist") 6 consecutive failures are needed, not 5: the sixth is
// the one that finally waits after the 30 s step.
constexpr size_t NO_NETWORK_ATTEMPTS_LIMIT = 6;

// Threshold for consecutiveWrongPasswordAttempts_ (above). THREE, not two. Reason
// 202 (AUTH_FAIL) is decided by Espressif's supplicant, which ships as a binary
// and CANNOT be read: there are documented cases where it shows up because of a
// weak signal or access point quirks, not only because of a wrong password. Two
// would be enough to be right almost every time, but a false positive sends to
// the portal someone whose password WAS correct, and that is worse than taking a
// couple of seconds longer. Three consecutive rejections can no longer be
// explained by a radio stumble.
//
// Why a low threshold is enough here, with no need for the extra margin that a
// nonexistent network gets:
//   1. WIFI_REASON_AUTH_FAIL is a VERDICT of Espressif's own driver, not our
//      inference over an ambiguous status -- see onDisconnect() below.
//   2. AUTH_FAIL has its own NATURAL brake against bursts: it is not in the
//      _isReconnectableReason list of WiFiGeneric.cpp, so the driver does NOT
//      retry on its own after an AUTH_FAIL (unlike NO_AP_FOUND,
//      HANDSHAKE_TIMEOUT or CONNECTION_FAIL, which ARE in that list and which the
//      driver repeats on its own, very fast, without waiting for our backoff).
//      The SECOND AUTH_FAIL can only arrive when THIS module relaunches the
//      connection from update() -- that is, there is at least the first step of
//      WIFI_BACKOFF_MS (~1 s) in between, plus the time the handshake itself
//      takes to fail again. That already spreads the AUTH_FAILs in time without
//      our having to stretch the threshold.
//
// Verified by reading WiFiGeneric.cpp of the installed framework (not from
// memory): see the big comment on onDisconnect(), below.
constexpr size_t WRONG_PASSWORD_ATTEMPTS_LIMIT = 3;

bool handlerRegistered_ = false;

// Local copy of the credentials passed to begin(): WiFi.begin()/reconnect() need
// the buffer to stay alive beyond the call, and the caller (main.cpp) may pass a
// pointer to a buffer that we do not control.
char ssid_[33];
char pass_[65];

// +-20% jitter on the table step. The last step is repeated fixed (with its own
// jitter) instead of continuing to grow.
uint32_t backoffWithJitter(size_t index) {
  const size_t i = index < WIFI_BACKOFF_N ? index : WIFI_BACKOFF_N - 1;
  const uint32_t base = WIFI_BACKOFF_MS[i];
  return base * (uint32_t)random(80, 121) / 100;
}

// ---------------------------------------------------------------------------
// Handler for WiFi.onEvent() on ARDUINO_EVENT_WIFI_STA_DISCONNECTED.
//
// WHY THIS EXISTS: an earlier version of this file did NOT hook into this event
// -- it counted consecutiveWrongPasswordAttempts_ by sampling WiFi.status() once
// per backoff step, exactly as consecutiveNoNetworkAttempts_ does today. That way
// of counting assumes WL_CONNECT_FAILED stays set long enough for someone to look
// at it. Reading WiFiGeneric.cpp of the framework installed in this project
// (~/.platformio/packages/framework-arduinoespressif32/libraries/WiFi/src/
// WiFiGeneric.cpp, function _eventCallback(), event
// ARDUINO_EVENT_WIFI_STA_DISCONNECTED) shows that it is NOT so:
//
//   uint8_t reason = event->event_info.wifi_sta_disconnected.reason;
//   if (reason == WIFI_REASON_NO_AP_FOUND) {
//     WiFiSTAClass::_setStatus(WL_NO_SSID_AVAIL);
//   } else if ((reason == WIFI_REASON_AUTH_FAIL) && !first_connect) {
//     WiFiSTAClass::_setStatus(WL_CONNECT_FAILED);
//   } else if (reason == WIFI_REASON_BEACON_TIMEOUT
//           || reason == WIFI_REASON_HANDSHAKE_TIMEOUT) {
//     WiFiSTAClass::_setStatus(WL_CONNECTION_LOST);
//   } else if (reason == WIFI_REASON_AUTH_EXPIRE) {
//     // (does not touch the status)
//   } else {
//     WiFiSTAClass::_setStatus(WL_DISCONNECTED);
//   }
//   ...
//   if (reason == WIFI_REASON_ASSOC_LEAVE) { /* nothing */ }
//   else if (first_connect) { first_connect = false; DoReconnect = true; }
//   else if (WiFi.getAutoReconnect() && _isReconnectableReason(reason)) {
//     DoReconnect = true;
//   }
//   ...
//   if (DoReconnect) { WiFi.disconnect(); WiFi.begin(); }   // the DRIVER
//                                                            // retries ON ITS
//                                                            // OWN, bypassing
//                                                            // our backoff!
//
// With a mistyped password, the board (seen in a real serial log) does NOT always
// receive the same disconnect reason -- it alternates between several, all from
// the SAME connection attempt:
//
//   Reason: 15  - WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT  (not in the `if` above ->
//                 falls to the `else` -> WL_DISCONNECTED, NOT WL_CONNECT_FAILED)
//   Reason: 202 - WIFI_REASON_AUTH_FAIL                (if it is NOT the first
//                 disconnect since boot -> DOES set WL_CONNECT_FAILED)
//   Reason: 205 - WIFI_REASON_CONNECTION_FAIL          (not in the `if` either ->
//                 WL_DISCONNECTED as well)
//
// And of those three reasons, TWO (15 and 205) ARE in the
// _isReconnectableReason() list of that same file -- so the DRIVER reconnects on
// its own, without waiting for update() (of this module) to look at anything. The
// result, sampling WiFi.status() as before: WL_DISCONNECTED is almost always seen
// (the "passing" reason of 15/205, which also reset the counter to 0 in the old
// code), and only very occasionally, if the sampling lands right after a 202, is
// WL_CONNECT_FAILED seen -- but by then the driver may ALREADY have retried on its
// own and put another, different reason on top. This explains, with the core code
// in front of us and not from memory, a live observation: 75 s of watching the
// board and only 2 attempts had advanced the old counter -- it was not that there
// were really only 2 attempts (the driver was retrying much faster than that on
// its own), it is that almost none of them left the status at the exact value this
// module knew how to read.
//
// THE FIX: hook the REASON of each disconnect directly in the event (below), not
// the status() derived from it. That way EVERY real AUTH_FAIL is counted,
// regardless of how fast the driver retries on its own in between or of when our
// backoff happens to look.
void onDisconnect(arduino_event_id_t event, arduino_event_info_t info) {
  (void)event;  // already filtered when subscribing, in begin() -- see there
  const uint8_t reason = info.wifi_sta_disconnected.reason;

  if (reason == WIFI_REASON_AUTH_FAIL) {
    consecutiveWrongPasswordAttempts_++;
    wrongPassword_ = consecutiveWrongPasswordAttempts_ >= WRONG_PASSWORD_ATTEMPTS_LIMIT;
  }
  // Any OTHER reason (4WAY_HANDSHAKE_TIMEOUT, CONNECTION_FAIL, BEACON_TIMEOUT,
  // UNSPECIFIED, NO_AP_FOUND...) does NOT touch this counter, on purpose: according
  // to the core itself (see the comment above) they are noise from the SAME
  // connection attempt with the SAME bad password -- resetting here with them in
  // between would reproduce exactly the bug that motivates this handler (never
  // accumulating a second AUTH_FAIL because there is always a 15 or a 205
  // interleaved). NO_AP_FOUND in particular has its own separate counter
  // (consecutiveNoNetworkAttempts_, sampled in update()) precisely because it does
  // not suffer from this problem and did not need touching.
}

}  // namespace

void begin(const char* ssid, const char* pass) {
  strncpy(ssid_, ssid, sizeof(ssid_) - 1);
  ssid_[sizeof(ssid_) - 1] = '\0';
  strncpy(pass_, pass, sizeof(pass_) - 1);
  pass_[sizeof(pass_) - 1] = '\0';

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);   // see wifi_mgr.h: it attacks the cause of the measured latency

  // ONCE in the life of the process: begin() could, in theory, be called again
  // (it resets backoff/counters), but subscribing again would stack a second
  // handler and onDisconnect() would count every AUTH_FAIL twice.
  // ARDUINO_EVENT_WIFI_STA_DISCONNECTED as the filter (not ARDUINO_EVENT_MAX): that
  // way this handler never even hears about the other WiFi events (STA_CONNECTED,
  // GOT_IP...) and there is no need to discard them by hand inside.
  if (!handlerRegistered_) {
    WiFi.onEvent(onDisconnect, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    handlerRegistered_ = true;
  }

  WiFi.begin(ssid_, pass_);
  backoffIndex  = 0;
  nextAttempt = millis() + backoffWithJitter(backoffIndex);
  consecutiveNoNetworkAttempts_ = 0;
  consecutiveWrongPasswordAttempts_ = 0;
  networkNotFound_ = false;
  wrongPassword_ = false;
}

bool connected() { return WiFi.status() == WL_CONNECTED; }

void update() {
  if (connected()) {
    backoffIndex = 0;   // the next drop starts again at the short step
    consecutiveNoNetworkAttempts_ = 0;
    consecutiveWrongPasswordAttempts_ = 0;
    networkNotFound_ = false;
    wrongPassword_ = false;
    return;
  }

  const uint32_t now = millis();
  if ((int32_t)(now - nextAttempt) < 0) return;   // not yet time

  // Only consecutiveNoNetworkAttempts_ is still looked at here, sampling the result
  // of the previous attempt right before launching the next one -- see its
  // comment, above, for why this part is left alone. consecutiveWrongPasswordAttempts_
  // is no longer touched in this function: onDisconnect() keeps it in real time
  // (see the big comment on that function).
  if (WiFi.status() == WL_NO_SSID_AVAIL) {
    consecutiveNoNetworkAttempts_++;
  } else {
    consecutiveNoNetworkAttempts_ = 0;
  }
  networkNotFound_ = consecutiveNoNetworkAttempts_ >= NO_NETWORK_ATTEMPTS_LIMIT;

  // reconnect() retries with the SSID/password already loaded by begin() -- cheaper
  // than a fresh begin(). It is still needed with AUTH_FAIL in between: that
  // reason, unlike NO_AP_FOUND/HANDSHAKE_TIMEOUT/CONNECTION_FAIL, is NOT in the
  // core's _isReconnectableReason() list (see onDisconnect()) -- so without this
  // call the node would stall after the first AUTH_FAIL, with nobody ever
  // retrying again.
  WiFi.reconnect();
  nextAttempt = now + backoffWithJitter(backoffIndex);
  if (backoffIndex < WIFI_BACKOFF_N - 1) backoffIndex++;
}

bool networkNotFound() { return networkNotFound_; }
bool wrongPassword() { return wrongPassword_; }

}  // namespace network
