// ===========================================================================
// main.cpp — The node. It orchestrates; it does not implement.
//
// State machine:
//
//   BOOT -> CONNECT_WIFI -> HANDSHAKE (/hello) -> SELF_TEST (/capabilities)
//        -> MONITORING (periodic /readings, every next_interval_min)
//
// CONNECT_WIFI is not a state with its own logic here: net::wifi_mgr
// reconnects in the background on every pass of loop(), and the three network
// states (HANDSHAKE/SELF_TEST/MONITORING) simply wait for a connection before
// trying anything. That way a WiFi drop in the middle of MONITORING does not
// restart the whole cycle; it only makes that call fail with `failure_network`
// and be retried with the normal backoff, while wifi_mgr reconnects on its own.
//
// Between "WiFi is up" and "HANDSHAKE can be attempted" there is a second wait,
// not shown in the diagram above: network::ntp (net/ntp.h). All three network
// states speak HTTPS (net/http_client.cpp validates the backend certificate),
// and that validation needs a correct clock — the ESP32 has no RTC. loop() does
// not let the state machine advance until network::ntp::synced().
//
// The node ALWAYS branches on the `code` of the error body, never on the HTTP
// status alone (the "two 403s trap"): BRAND_INVALID is the ONLY code in the
// whole protocol that is terminal.
// ===========================================================================
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

#include "arms/ir_rx.h"
#include "arms/fan_arm.h"
#include "arms/light_arm.h"
#include "arms/pump_arm.h"
#include "arms/registry.h"
#include "camera/camera.h"
#include "camera/photometer.h"
#include "config/config.h"
#if __has_include("config/secrets.h")
  #include "config/secrets.h"
#endif
#include "net/http_client.h"
#include "net/mqtt_client.h"
#include "net/ntp.h"
#include "net/nvs_store.h"
#include "net/ota_client.h"
#include "net/ota_version.h"
#include "net/portal.h"
#include "net/wifi_mgr.h"
#include "protocol/cadence.h"
#include "protocol/control.h"
#include "protocol/protocol.h"
#include "sensors/light.h"
#include "sensors/sensors.h"
#include "ui/button.h"
#include "ui/led_state.h"

// ---------------------------------------------------------------------------
// OTA client PROTECTION 1 — defer the core's automatic image confirmation.
//
// This MUST be extern "C": verifyRollbackLater() is a `weak` symbol declared in
// esp32-hal-misc.c, which is plain C (not C++) and is not in any public header.
// Overriding it from C++ WITHOUT extern "C" does not replace it at link time
// (the name gets mangled), and it compiles cleanly without any warning, leaving
// the default behavior untouched (initArduino() confirms the image BEFORE
// setup() ever runs). In that case none of the other three protections would
// matter: the image would already be confirmed before this file had a chance
// to check anything.
extern "C" bool verifyRollbackLater() { return true; }

// ---------------------------------------------------------------------------
// Identity and credentials
//
// Two paths, resolved in resolveCredentials() (called at the start of setup(),
// right after computeDeviceId()):
//
//   1. DEVELOPMENT SHORTCUT: secrets.h defines both WIFI_SSID and DEVICE_TOKEN
//      -> they are used as they are and the portal is never considered. NVS is
//      not touched at all on this path.
//   2. FLEET ("cable-free configuration portal"): without that full shortcut,
//      everything comes from NVS (net/nvs_store.h). If no WiFi is stored,
//      network::portal::run() brings up the portal and does NOT return — it
//      reboots the node as soon as the user saves their configuration.
//
// BRAND_KEY, API_BASE, MQTT_HOST and MQTT_PORT are not part of this split: they
// are factory values (config.h), the same for the whole fleet, and do not
// depend on NVS.
// ---------------------------------------------------------------------------
static char deviceId[protocol::MAX_DEVICE_ID];
static char deviceToken[protocol::MAX_DEVICE_TOKEN];
static char wifiSsidRuntime[33];
static char wifiPassRuntime[65];
static char mqttUserRuntime[33];
static char mqttPassRuntime[65];
static char pairingCodeRuntime[24];   // "" if none is pending redemption
static bool pairingCodeDiscarded = false;
// true if pairingCodeRuntime came from the portal/NVS (path 2 above): only
// then does a PAIRING_CODE_INVALID send the node back to the portal to ask for
// a new one (see handshake()). In the development shortcut the fixed code from
// secrets.h is simply discarded and the node keeps waiting, as before.
static bool pairingFromPortal = false;
// true on path 2 (fleet/NVS): only then does main.cpp write to NVS
// (device_token after redemption) and only then does the held button
// (ui/button.h) have a stored WiFi and a portal to return to. In the
// development shortcut NVS is not open (store::begin() is not called on that
// path), and not touching it is exactly right.
static bool useNvs = false;
// true if the node ALREADY has a real pairing, not just a stored WiFi network,
// by two different routes: (1) as soon as setup() reads a device_token that was
// already in NVS from a previous boot (resolveCredentials(), below), or (2) as
// soon as the backend confirms it DURING THIS boot (the PAIRED or
// TOKEN_DELIVERED branches of handshake(), below) — for a node that booted
// without (1) because it really is new. loop() uses this to avoid returning to
// the portal automatically via network::networkNotFound() once it gets here:
// that mechanism exists for a node that is STILL trying its first connection
// (the real-world case: NO_AP_FOUND forever without ever having paired), not to
// evict a node that already works and just suffered a router outage longer than
// usual. There, a repeated WL_NO_SSID_AVAIL is indistinguishable from the
// outside from a router rebooting, and sending the node to the portal would
// leave it out of service until someone went in person to redo the
// configuration — a much worse cost than continuing to retry with wifi_mgr's
// normal backoff (capped at 30 s per attempt, indefinitely).
static bool nodeAlreadyPaired = false;

// Counts CONSECUTIVE /hello attempts that did not even get a readable response
// (network failure or a body that does not parse). Unlike
// network::networkNotFound() (wifi_mgr.h), this can happen with WiFi perfectly
// connected: DNS that does not resolve, a backend that is down, a captive
// portal that returns HTML instead of JSON... It resets to 0 as soon as a
// readable response DOES arrive (whatever the branch), and only matters while
// !nodeAlreadyPaired (see fallBackToPortalOnServerUnreachable()).
static size_t consecutiveHandshakeNoServerAttempts = 0;

// ---------------------------------------------------------------------------
// Settings sent by the server
//
// Source of truth in RAM, synchronized with NVS (net/nvs_store.h) every time
// they change: light_exposure/light_gain are atomic, and -1 in
// currentLightExposure is the "not calibrated" sentinel — the same one used by
// store::Credentials::light_exposure.
// ---------------------------------------------------------------------------
static int32_t currentLightExposure = -1;
static int32_t currentLightGain   = 0;
static protocol::PhotoProfile currentPhotoProfile;   // initialized in setup()
// Last `light_brightness` from the server, kept only to persist it in NVS as it
// arrives (it no longer drives anything: the lamp is infrared, with no brightness of its own).
static uint8_t currentServerBrightness = LIGHT_BRIGHTNESS_DEFAULT;

static void computeDeviceId() {
#if defined(DEVICE_ID)
  // A development secrets.h pins a specific device_id because a device_token
  // has already been issued for it in the database: deriving it from the eFuse
  // here would give a different id and that token would belong to nobody. In a
  // product build secrets.example.h does NOT define DEVICE_ID, and it falls
  // back to the eFuse, which is the real, immutable identity of the hardware.
  strncpy(deviceId, DEVICE_ID, sizeof(deviceId) - 1);
  deviceId[sizeof(deviceId) - 1] = '\0';
#else
  const uint64_t mac = ESP.getEfuseMac();
  snprintf(deviceId, sizeof(deviceId), "esp32-%04x%08x",
           (uint16_t)(mac >> 32), (uint32_t)mac);
#endif
}

static void copy(char* destination, size_t capacity, const char* source) {
  strncpy(destination, source ? source : "", capacity - 1);
  destination[capacity - 1] = '\0';
}

// See the big comment above: chooses between the development shortcut and the
// NVS/portal path. If it enters the portal, THIS FUNCTION DOES NOT RETURN — the
// node reboots as soon as the user saves their configuration
// (network::portal::run()), so the rest of setup() never runs on that pass.
static void resolveCredentials() {
#if defined(WIFI_SSID) && defined(DEVICE_TOKEN)
  copy(wifiSsidRuntime, sizeof(wifiSsidRuntime), WIFI_SSID);
  copy(wifiPassRuntime, sizeof(wifiPassRuntime), WIFI_PASS);
  copy(deviceToken, sizeof(deviceToken), DEVICE_TOKEN);
#if defined(PAIRING_CODE)
  copy(pairingCodeRuntime, sizeof(pairingCodeRuntime), PAIRING_CODE);
#endif
  useNvs = false;
#else
  store::begin();

  const store::Credentials c = store::load();
  copy(deviceToken, sizeof(deviceToken), c.device_token);
  copy(pairingCodeRuntime, sizeof(pairingCodeRuntime), c.pairing_code);
  copy(mqttUserRuntime, sizeof(mqttUserRuntime), c.mqtt_user);
  copy(mqttPassRuntime, sizeof(mqttPassRuntime), c.mqtt_pass);
#if defined(MQTT_USER) && defined(MQTT_PASS)
  // A development secrets.h may also bring MQTT credentials without the full
  // shortcut (WIFI_SSID+DEVICE_TOKEN) — they are adopted into NVS so the rest
  // of the node always reads from a single place (net/mqtt_client.cpp).
  if (mqttUserRuntime[0] == '\0') {
    copy(mqttUserRuntime, sizeof(mqttUserRuntime), MQTT_USER);
    copy(mqttPassRuntime, sizeof(mqttPassRuntime), MQTT_PASS);
    store::saveMqtt(mqttUserRuntime, mqttPassRuntime);
  }
#endif
  pairingFromPortal = pairingCodeRuntime[0] != '\0';
  useNvs = true;

  if (c.wifi_ssid[0] == '\0') {
    // No stored WiFi: nothing to do but open the portal.
    // run() reboots the node on save -- it does not return here.
    network::portal::run(deviceId);
    return;   // unreachable in practice; kept for readability
  }
  copy(wifiSsidRuntime, sizeof(wifiSsidRuntime), c.wifi_ssid);
  copy(wifiPassRuntime, sizeof(wifiPassRuntime), c.wifi_pass);
#endif
}

// Random UUID v4 for reading_id. The backend requires the strict format:
// version nibble '4' and variant nibble in [89ab].
static void generateUuidV4(char destination[protocol::MAX_READING_ID]) {
  uint8_t b[16];
  for (int i = 0; i < 16; i++) b[i] = (uint8_t)esp_random();
  b[6] = (uint8_t)((b[6] & 0x0F) | 0x40);
  b[8] = (uint8_t)((b[8] & 0x3F) | 0x80);
  snprintf(destination, protocol::MAX_READING_ID,
    "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
    b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
    b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
}

// ---------------------------------------------------------------------------
// State machine and network backoff state
// ---------------------------------------------------------------------------
enum class State : uint8_t { HANDSHAKE, SELF_TEST, MONITORING, STOPPED };
static State state = State::HANDSHAKE;

static uint16_t monitoringIntervalMin = READ_INTERVAL_MIN_DEFAULT;  // adjusted by the backend
static_assert(READ_INTERVAL_MIN_MAX == protocol::cadence::INTERVAL_MIN_MAX,
              "config.h and protocol::cadence must agree on the interval cap (2880 min)");
static uint32_t nextAction    = 0;   // millis() at which the next call is due
static size_t   httpBackoffIndex = 0;  // current step of HTTP_BACKOFF_MS

static bool dueNow() { return (int32_t)(millis() - nextAction) >= 0; }
static void scheduleInMs(uint32_t ms) { nextAction = millis() + ms; }
static void resetHttpBackoff() { httpBackoffIndex = 0; }

// ---------------------------------------------------------------------------
// Persisted interval and server cadences
// ---------------------------------------------------------------------------
// Adopts a received next_interval_min (0 = "keep"). Saves it to NVS ONLY if it changes
// (nvs_store::saveInterval checks that): so a reboot does not go back to the factory 30 min.
static void applyInterval(uint16_t minutes) {
  if (minutes == 0 || !protocol::cadence::intervalValid(minutes)) return;
  if (minutes != monitoringIntervalMin) {
    Serial.printf("[INTERVAL] %u -> %u min.\n", (unsigned)monitoringIntervalMin, (unsigned)minutes);
    monitoringIntervalMin = minutes;
  }
  if (useNvs) store::saveInterval(minutes);
}

// The latest deadlines given by the server (UTC epoch, s; 0 = not provided). They are REPLACED with each
// readable 2xx response from /capabilities or /readings: if the server stops sending next_photo_at
// (short interval), the node goes back to taking a photo on every reading. scheduleNext() discards those
// that have already passed or are absurd (odd clocks), so there is no need to clear them here.
static protocol::cadence::Deadlines serverDeadlines = {0, 0};
// Does the NEXT reading carry a photo? Starts true: the first one after boot is the power-on test, with photo.
// It is false only between a next_read_at measurement and the separate daily photo.
static bool nextReadingWithPhoto = true;

static void adoptDeadlines(uint32_t nextReadAt, uint32_t nextPhotoAt) {
  serverDeadlines.next_read_at  = nextReadAt;
  serverDeadlines.next_photo_at = nextPhotoAt;
}

// Schedules the next reading: aligned to the clock if the server gave deadlines and the time is known;
// otherwise `monitoringIntervalMin` from NOW (the classic behavior). epoch -> millis(): the wait is computed
// in seconds with time() and added to millis() ONCE (cadence.h); the wait is capped at 3 days, far below
// the 24.8 days that dueNow() tolerates.
static void scheduleNextReading() {
  const protocol::cadence::Schedule p = protocol::cadence::scheduleNext(
      network::ntp::epoch(), monitoringIntervalMin, serverDeadlines);
  scheduleInMs(p.waitS * 1000UL);
  nextReadingWithPhoto = p.withPhoto;
  Serial.printf("[CADENCE] next reading in %lu s (%s, %s).\n", (unsigned long)p.waitS,
                p.alignedReading ? "clock-aligned" : "from now",
                p.withPhoto ? "with photo" : "no photo: the daily photo is separate");
}

// Retryable classes: 429/500/502/503/504 and network failure. Everything else
// (400/401/403/404/409/413/422) means "do not retry with THIS payload", but
// the node stays alive except for BRAND_INVALID.
static bool isRetryable(const net::Response& r) {
  if (r.failure_network) return true;
  switch (r.status) {
    case 429: case 500: case 502: case 503: case 504: return true;
    default: return false;
  }
}

// Steps through HTTP_BACKOFF_MS with ±20% jitter, unless the response carries
// Retry-After (always on 429): that header overrides the table.
static void applyBackoffStep() {
  const size_t i = httpBackoffIndex < HTTP_BACKOFF_N ? httpBackoffIndex : HTTP_BACKOFF_N - 1;
  const uint32_t base = HTTP_BACKOFF_MS[i];
  scheduleInMs(base * (uint32_t)random(80, 121) / 100);
  if (httpBackoffIndex < HTTP_BACKOFF_N - 1) httpBackoffIndex++;
}
static void applyBackoff(const net::Response& r) {
  if (r.status == 429 && r.retry_after_s > 0) {
    scheduleInMs(r.retry_after_s * 1000UL);
    return;
  }
  applyBackoffStep();
}
// No response to look at (the call was never made): the normal step. A temporary `net::Response{}` used to be
// built here, but with a 2 KB buffer it no longer fits on the stack.
static void applyBackoff() { applyBackoffStep(); }

// The HTTP response does NOT live on loop()'s stack. `net::Response` weighs ~2.1 KB
// (JSON_INPUT_BUFFER = 2048) and there used to be 8 copies in 2.4-3.6 KB frames. There is ONE, static
// and shared. It is safe because everything runs on the loop() thread and:
//  · HTTP calls are synchronous and do NOT pump MQTT (HTTPClient does not call PubSubClient::loop());
//  · MQTT callbacks only run inside network::mqtt::update() (one line of loop(), before any
//    handshake()/selfTest()/measure()...), i.e. never while another function has `resp` in use;
//  · no function keeps `resp` alive while calling another that also uses it (checked: the ones that
//    read it after the POST only call the settings/MQTT-ack helpers afterwards, which do not touch it).
// Every post*() clears it on entry (http_client.cpp::clear).
static net::Response& httpResponse() {
  static net::Response r;
  return r;
}

// ---------------------------------------------------------------------------
// Serial diagnostics
// ---------------------------------------------------------------------------
static void printReading(const protocol::Reading& l) {
  Serial.print("air ");
  if (isnan(l.air_temp)) Serial.print("  --.- C   --.- %RH");
  else Serial.printf("%5.1f C  %5.1f %%RH", l.air_temp, l.air_humidity);

  Serial.print("   soil ");
  if (isnan(l.soil_moisture)) Serial.print(" --.- %");
  else Serial.printf("%5.1f %%", l.soil_moisture);

  Serial.print("   light ");
  if (isnan(l.light_value)) Serial.print("  n/a");
  else Serial.printf("%5.1f %s", l.light_value, l.light_unit ? l.light_unit : "?");

  Serial.println();
}

// ---------------------------------------------------------------------------
// MQTT — incoming order and ACK
//
// Three arms have a real driver: `light`, the infrared grow lamp
// (emitter on IO4, arms/light_arm.h), and the two 12 V transistor-driven ones:
// `fan` (IO2, arms/fan_arm.h) and `valve`, the pump (IO12,
// arms/pump_arm.h). The rest of the closed vocabulary (heater/doser/canopy)
// exists in protocol::orderSupported() but has no hardware behind it on this
// node, so it is not even registered in `armRegistry` — that is enough for
// processOrderMqtt() to answer "not_installed" without a second list of
// "arms that do not exist yet".
// ---------------------------------------------------------------------------
static arms::Registry armRegistry;

static void publishAckMqtt(const char* decision_id, bool executed,
                            const char* result, uint32_t duration_ms) {
  // Worst case: device_id (31) + decision_id (39) at the limit, "not_installed"
  // (the longest result) and a 10-digit duration_ms -- that is 170 bytes of
  // JSON; 224 leaves headroom without being the readings' 1 KB
  // JSON_OUTPUT_BUFFER, which would waste stack memory here.
  char body[224];
  const size_t n = protocol::buildAck(body, sizeof(body), deviceId,
                                           decision_id, executed, result,
                                           duration_ms);
  if (n == 0) {
    Serial.println("[MQTT] the ACK could not be built; discarding it.");
    return;
  }
  if (!network::mqtt::publishAck(body, n)) {
    Serial.println("[MQTT] ACK not published (no MQTT connection right now).");
  }
}

// ACK for an "on" with the attached optical verification, if there was one. Worst
// case 170 B unverified − 12 ("ok" instead of "not_installed") + 69 (the three
// new keys) ≈ 227 B, already above publishAckMqtt()'s 224:
// 320 leaves real headroom under the MQTT client's setBufferSize(512) ceiling
// minus the topic and header. If it did not fit with verification, it falls
// back to the basic ACK — the whole ACK is never lost because of this.
static void publishLightAckMqtt(const char* decision_id, uint32_t duration_ms,
                               bool hadVerification, float lumaBefore,
                               float lumaAfter, bool saturatedAfter) {
  char body[320];
  size_t n = 0;
  if (hadVerification) {
    n = protocol::buildAckWithVerification(body, sizeof(body), deviceId,
        decision_id, true, "ok", duration_ms, true,
        lumaBefore, lumaAfter, saturatedAfter);
  }
  if (n == 0) {
    n = protocol::buildAck(body, sizeof(body), deviceId, decision_id,
                                true, "ok", duration_ms);
  }
  if (n == 0) {
    Serial.println("[MQTT] the light ACK could not be built; discarding it.");
    return;
  }
  if (!network::mqtt::publishAck(body, n)) {
    Serial.println("[MQTT] light ACK not published (no MQTT connection right now).");
  }
}

// ---------------------------------------------------------------------------
// The `light` order: the light is a STATE.
//
// THE ACK GOES OUT ON EMIT, not at the end of the timer (at most, after the
// camera verification of `on`). A 16 h timer with the ACK at the end would make
// the server, which sweeps after 30 s (ACK_TIMEOUT_MS_DEFAULT), consider an
// order lost even though it was executed fine. The end of the timer is
// reported separately, with the `arm_state` event (publishNodeEvents(), below).
//
// HOW LONG IT TAKES. What blocks this function is only the camera-verified `on`:
//   measure "before" (reconfigure to GRAYSCALE + discard 4 frames, ~1 s)
//   + emit (~0.1 s) + LAMP_WAIT_AFTER_IR_MS (2 s: the lamp takes time to
//   turn on and the camera to see the change) + measure "after" (~0.5 s)
//   + back to JPEG (~0.5 s)  =>  ~4-5 s, capped by ORDER_VERIFICATION_MAX_TIME_MS
//   (8 s), after which the verification is dropped and the ACK goes out without
//   it. `off`, `press` and `dim` do not measure: they only emit (a 5-step `dim` =
//   4 x 350 ms + 5 emissions, ~2 s). Worst case of two chained orders:
//   ~10 s, well below the server's 30 s sweep. NOT measured on the bench.
// ---------------------------------------------------------------------------
static void dispatchLight(const protocol::Order& o) {
  const char* action = o.action;

  if (strcmp(action, "on") == 0) {
    // The `max_value` that `ctl_cmd config` set for the light caps the timer (never above the
    // compiled one, 16 h). A held light (value 0) has no timer to cap.
    if (o.value > (float)arms::light::effectiveCeilingS()) {
      Serial.printf("[light] on: value=%.0f exceeds the effective ceiling (%u s): not emitted.\n",
                    o.value, (unsigned)arms::light::effectiveCeilingS());
      publishAckMqtt(o.decision_id, false, "error", 0);
      return;
    }
    // BEFORE/AFTER optical verification: calibrated setting if there is one,
    // otherwise exposure 100/gain 0 (the same default used to test without
    // calibration). If the camera cannot measure, `hadVerification` stays
    // false and the ACK goes out without the three keys (they are optional).
    // It is the camera, and only the camera, that discovers a single-button
    // remote that TOGGLES (the "turn on" would have turned the lamp off).
    const int expVerify = (currentLightExposure >= 0) ? (int)currentLightExposure : 100;
    const int gainVerify = (currentLightExposure >= 0) ? (int)currentLightGain   : 0;
    const uint32_t verificationStart = millis();
    float lumaBefore = NAN, lumaAfter = NAN, pctSaturatedAfter = 0.0f;
    bool hadVerification = photometer::reconfigureGrayscale(expVerify, gainVerify) &&
                            photometer::measureMean(lumaBefore, pctSaturatedAfter);

    const bool emitted = arms::light::turnOn(
        o.ir_on, o.ir_off.present ? &o.ir_off : nullptr, o.value);

    if (emitted && hadVerification) {
      delay(arms::light::params().wait_ms);   // the lamp does not react instantly (configurable)
      hadVerification = photometer::measureMean(lumaAfter, pctSaturatedAfter);
    }
    photometer::restoreJpegWithProfile(currentPhotoProfile);   // ALWAYS, whatever happens

    if (!emitted) {
      Serial.println("[light] on: could not emit the code (unsupported protocol).");
      publishAckMqtt(o.decision_id, false, "error", 0);
      return;
    }
    // The config.h budget assumes the factory wait; if the user raised it, the budget rises with it.
    const uint32_t verifyBudget = ORDER_VERIFICATION_MAX_TIME_MS - LAMP_WAIT_AFTER_IR_MS +
                                      arms::light::params().wait_ms;
    if (millis() - verificationStart > verifyBudget) {
      Serial.println("[light] optical verification dropped: it exceeded its budget.");
      hadVerification = false;
    }
    publishLightAckMqtt(o.decision_id, arms::light::durationMs(), hadVerification,
                       hadVerification ? lumaBefore : NAN,
                       hadVerification ? lumaAfter  : NAN,
                       hadVerification && (pctSaturatedAfter > 2.0f));
    return;
  }

  // off / press / dim: they only emit, no verification (only "on" carries it).
  bool ok = false;
  if (strcmp(action, "off") == 0)        ok = arms::light::turnOff(o.ir_off);
  else if (strcmp(action, "press") == 0) ok = arms::light::press(o.ir_press);
  else if (strcmp(action, "dim") == 0)   ok = arms::light::intensity(o.ir_step, o.steps);

  if (!ok) Serial.printf("[light] %s: could not emit.\n", action);
  publishAckMqtt(o.decision_id, ok, ok ? "ok" : "error",
                  ok ? arms::light::durationMs() : 0);
}

// ---------------------------------------------------------------------------
// The `valve` (pump) and `fan` orders.
//
// Unlike the light, the ACK goes out WHEN THE PULSE ENDS, with a MEASURED
// `duration_ms` (how long the pin was actually HIGH): the server waits `value` +
// 30 s for these arms. Here only the pulse is started; the shutoff is done by a
// hardware timer (pulse_arm.h) and loop() sends the ACK via publishPulseEnds().
//
// These cases are answered IMMEDIATELY with `executed:false`, without touching the pin:
//   - `value` above the effective ceiling (or NaN, or <= 0: the pump and fan are
//     not held) or the node could not arm the shutoff: `error`;
//   - the arm is already running, or its previous ACK has not gone out (it is REJECTED,
//     not replaced: see pulse_logic.h): `busy`. This is not a fault: the server
//     stores it without raising an alert or notice. (The server must know `busy` BEFORE
//     this firmware is deployed.)
// ---------------------------------------------------------------------------
static void publishPulseEnd(arms::pulse::PulseArm& arm);

static void dispatchPulse(const protocol::Order& o, arms::pulse::PulseArm& arm) {
  using arms::pulse::Decision;

  // If the previous pulse has just ended and loop() has not collected it yet, it is collected
  // and its ACK sent NOW: that way an order arriving right after is not rejected
  // because of a one-pass window.
  arm.update();
  publishPulseEnd(arm);

  if (strcmp(o.action, "off") == 0) {
    // `fan:off`: switch off now. The ACK of the order that turned it on still goes out through
    // publishPulseEnds(), with the time measured up to here.
    const bool wasRunning = arm.stop();
    Serial.printf("[%s] off (%s).\n", arm.type(), wasRunning ? "was running" : "already stopped");
    publishAckMqtt(o.decision_id, true, "ok", 0);
    return;
  }

  const Decision d = arm.request(o.value, o.decision_id);
  switch (d) {
    case Decision::ACCEPTED:
      Serial.printf("[%s] running %.1f s (effective ceiling %u s, compiled %u s).\n", arm.type(),
                    o.value, (unsigned)arm.effectiveCeiling(), (unsigned)arm.compiledCeiling());
      return;   // the ACK goes out when it ends
    case Decision::OVER_CEILING:
      Serial.printf("[%s] value=%.1f exceeds the effective ceiling (%u s): pin untouched.\n",
                    arm.type(), o.value, (unsigned)arm.effectiveCeiling());
      break;
    case Decision::BUSY:
      Serial.printf("[%s] order rejected: the arm is still running or its ACK is pending.\n", arm.type());
      break;
    case Decision::INVALID:
      Serial.printf("[%s] invalid order (value=%.2f): pin untouched.\n", arm.type(), o.value);
      break;
  }
  publishAckMqtt(o.decision_id, false, arms::pulse::resultAck(d), 0);
}

// The deferred ACK of a finished pulse: retried on every pass until it goes
// out (without MQTT the arm stays "busy" and accepts no other order, so the
// pending ACK is never overwritten). The shutoff already happened on its own.
static void publishPulseEnd(arms::pulse::PulseArm& arm) {
  const char* decisionId = nullptr;
  uint32_t durationMs = 0;
  if (!arm.peekEnd(decisionId, durationMs)) return;

  char body[224];
  const size_t n = protocol::buildAck(body, sizeof(body), deviceId,
                                           decisionId, true, "ok", durationMs);
  if (n == 0) {   // cannot be built: retrying will not fix it
    Serial.printf("[%s] the end ACK could not be built; discarding it.\n", arm.type());
    arm.endPublished();
    return;
  }
  if (network::mqtt::publishAck(body, n)) {
    Serial.printf("[%s] finished: %u ms measured; ACK published.\n", arm.type(), (unsigned)durationMs);
    arm.endPublished();
  }
}

static void publishPulseEnds() {
  publishPulseEnd(arms::pump::arm());
  publishPulseEnd(arms::fan::arm());
}

static void processOrderMqtt(const char* payload, size_t length) {
  protocol::Order order;
  const protocol::Result r = protocol::parseOrder(payload, length, order);

  if (r != protocol::Result::OK) {
    // parseOrder() leaves order.decision_id empty on ANY error, on
    // purpose (safe state) -- so a second, more permissive pass is the only
    // way to report a rejected order.
    char decisionId[protocol::MAX_DECISION];
    const size_t n = protocol::extractDecisionId(payload, length,
                                                   decisionId, sizeof(decisionId));
    Serial.printf("[MQTT] order rejected: %s\n", protocol::name(r));
    if (n > 0) publishAckMqtt(decisionId, false, protocol::resultAck(r), 0);
    else       Serial.println("[MQTT] ...no readable decision_id; no ACK sent.");
    return;
  }

  if (!armRegistry.isInstalled(order.arm)) {
    Serial.printf("[MQTT] arm not installed: %s\n", order.arm);
    publishAckMqtt(order.decision_id, false, "not_installed", 0);
    return;
  }

  // orderSupported() already validated arm+action inside parseOrder().
  if (strcmp(order.arm, "light") == 0) {
    dispatchLight(order);
    return;
  }
  if (strcmp(order.arm, "valve") == 0) {
    dispatchPulse(order, arms::pump::arm());
    return;
  }
  if (strcmp(order.arm, "fan") == 0) {
    dispatchPulse(order, arms::fan::arm());
    return;
  }

  // Unreachable as long as armRegistry only registers light/valve/fan (above it
  // would already have returned not_installed) -- left explicit instead of a
  // silent default, in case an arm without a driver is ever registered.
  publishAckMqtt(order.decision_id, false, "not_installed", 0);
}

// ---------------------------------------------------------------------------
// Node events — jardinero/{device_id}/event
//
// `boot`: ONE per boot, as soon as there is an MQTT session. `arm_state`: when the
// lamp changes on its own (end of the timer, re-arm, or shutoff after a
// reboot). Timestamps are UTC epoch and are OMITTED without NTP time (they are
// not made up). If there is no MQTT session at that moment the event stays pending and
// is retried on every pass; for `arm_state` only the LAST state matters, so
// a new change replaces the pending one. The timer shutoff is verified with
// the camera: if after 3 emissions the light did not go down, the state
// goes out as "unknown". `arm_state` has no `camera_confirmed` field and the
// server ignores keys it does not know, so the verified result travels
// only in `state` itself (off = confirmed or no measurement; unknown = unconfirmed).
// ---------------------------------------------------------------------------
static bool bootPending = true;

// Reset reason from esp_reset_reason() in the event vocabulary
// (letters, digits and `_`, up to 40). Only the trivial cases are covered here.
static const char* restartReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_watchdog";
    case ESP_RST_TASK_WDT:  return "task_watchdog";
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

// Heartbeat every 5 min with an MQTT session. Independent of the reading intervals: it is
// called on every pass of loop() and a long reading only delays it by as long as it lasts (seconds).
// PubSubClient only publishes with QoS 0 (the contract asks for 1): a lost heartbeat does not matter, the
// next one arrives 5 min later and the server considers the node down after 15.
static protocol::heartbeat::State heartbeatState = {false, 0, false, false};

static void publishHeartbeat() {
  const uint32_t now = millis();
  if (!protocol::heartbeat::due(heartbeatState, network::mqtt::connected(), now)) return;
  char body[96];
  const size_t n = protocol::buildHeartbeatEvent(body, sizeof(body), deviceId);
  if (n > 0 && network::mqtt::publishEvent(body, n)) {
    protocol::heartbeat::sent(heartbeatState, now);
    Serial.println("[event] heartbeat published.");
  }
}

static void publishNodeEvents() {
  if (!network::mqtt::connected()) return;
  char body[192];

  // `boot` first: the server marks the lamp as unknown when it sees it, and the
  // `arm_state` reporting the re-arm has to arrive AFTER to correct that.
  if (bootPending) {
    const size_t n = protocol::buildBootEvent(body, sizeof(body), deviceId,
                                                    restartReason());
    if (n > 0 && network::mqtt::publishEvent(body, n)) {
      bootPending = false;
      Serial.printf("[event] boot (%s) published.\n", restartReason());
    }
    return;   // one event per pass: the next one on the next pass
  }

  // The pending change lives in light_arm (peekChange/changePublished): a new order
  // invalidates it there, so a stale arm_state never goes out after it.
  arms::light::StateChange c;
  if (!arms::light::peekChange(c)) return;
  const char* state = c.unknown ? "unknown" : (c.isOn ? "on" : "off");
  const size_t n = protocol::buildArmStateEvent(body, sizeof(body), deviceId,
      state, c.since, c.until);
  if (n > 0 && network::mqtt::publishEvent(body, n)) {
    arms::light::changePublished();
    Serial.printf("[event] arm_state light=%s published.\n", state);
  } else if (n == 0) {
    arms::light::changePublished();   // cannot be built: retrying would not fix it
  }
}

// ---------------------------------------------------------------------------
// Camera verification of the timer shutoff. light_arm.cpp
// does not know about the camera: it is handed this trio. Without a camera or without calibration `open()`
// returns false and the node emits `off` just once, as before.
// ---------------------------------------------------------------------------
static bool verifyOpen() {
  if (!camera::available() || currentLightExposure < 0) return false;
  return photometer::reconfigureGrayscale((int)currentLightExposure, (int)currentLightGain);
}
static bool verifyMeasure(float& luma) {
  float pctSaturated = 0.0f;
  return photometer::measureMean(luma, pctSaturated);
}
static void verifyClose() { photometer::restoreJpegWithProfile(currentPhotoProfile); }

// ---------------------------------------------------------------------------
// Learn a button — jardinero/{device_id}/ir_cmd
//
// The MQTT callback ONLY validates and raises a flag (same pattern as
// read_cmd): listening on the receiver and the HTTPS upload happen in loop(). The
// listening does not block (arms/ir_rx.h); the upload does, like any POST, and
// so it waits for WiFi and time. What happens to a `light` order during
// learning: it is executed, with the receiver suspended while it emits (ir_rx.h).
// ---------------------------------------------------------------------------
static bool                      irLearnPending = false;
static protocol::IrCommand      irLearnCmd;
static bool                      irResultPending = false;
static arms::ir::LearningResult irResult;
static uint32_t                  irResultSinceMs = 0;
// The request expires on the server at timeout_s + 15 s: retrying the upload
// beyond that would be pointless.
static constexpr uint32_t IR_UPLOAD_EXPIRY_MS = 15000;

static void processIrOrderMqtt(const char* payload, size_t length) {
  protocol::IrCommand cmd;
  if (protocol::parseIrCommand(payload, length, cmd) != protocol::Result::OK) {
    Serial.println("[MQTT] ir_cmd rejected: invalid JSON, kind other than learn, or request_id that is not a UUID v4.");
    return;
  }
  irLearnCmd = cmd;
  irLearnPending = true;
}

static void saveIrResult(const arms::ir::LearningResult& r) {
  irResult = r;
  irResultPending = true;
  irResultSinceMs = millis();
}

// Listening (does not block). It goes before loop()'s WiFi/NTP gates: the
// window is timed with millis() even if the network drops.
static void handleIrLearning() {
  if (irLearnPending) {
    irLearnPending = false;
    arms::ir::LearningResult failure;
    if (!arms::ir::learn(irLearnCmd.request_id, irLearnCmd.timeout_s, failure)) {
      Serial.println("[IR] the receiver is not in a condition to listen (IO15 held low).");
      saveIrResult(failure);
    } else {
      Serial.printf("[IR] learning %s for %u s.\n", irLearnCmd.request_id,
                    (unsigned)irLearnCmd.timeout_s);
    }
  }
  arms::ir::LearningResult r;
  if (arms::ir::update(r)) {
    if (r.ok) Serial.printf("[IR] learned: %s, %u bits.\n", r.ir_protocol, (unsigned)r.bits);
    else      Serial.printf("[IR] learning ended without a code: %s.\n", r.error);
    saveIrResult(r);
  }
}

// Upload (blocks for as long as a POST takes): only with WiFi and time, after the gates.
static void uploadIrResult() {
  if (!irResultPending) return;
  if ((uint32_t)(millis() - irResultSinceMs) > IR_UPLOAD_EXPIRY_MS) {
    Serial.println("[IR] the result expired without being uploaded; discarding it.");
    irResultPending = false;
    return;
  }
  char body[256];
  const size_t n = irResult.ok
      ? protocol::buildIrOkResult(body, sizeof(body), deviceId,
            irResult.request_id, irResult.ir_protocol, irResult.code,
            irResult.bits)
      : protocol::buildIrErrorResult(body, sizeof(body), deviceId,
            irResult.request_id, irResult.error);
  if (n == 0) {
    Serial.println("[IR] the result could not be built; discarding it.");
    irResultPending = false;
    return;
  }
  net::Response& resp = httpResponse();
  net::postIrResult(body, deviceToken, resp);
  Serial.printf("[IR] result uploaded: status=%d.\n", resp.status);
  // Any server response closes the matter (200 ok, 409 expired or
  // cancelled, 4xx malformed); only a network failure is retried.
  if (!resp.failure_network) irResultPending = false;
}

// ---------------------------------------------------------------------------
// On-demand photometer — jardinero/{device_id}/photometer_cmd
// ---------------------------------------------------------------------------
static void processPhotometerOrderMqtt(const char* payload, size_t length) {
  protocol::PhotometerCommand cmd;
  const protocol::Result r = protocol::parsePhotometerCommand(payload, length, cmd);
  if (r != protocol::Result::OK) {
    // Without a reliable request_id there is nobody to notify (same criterion as a
    // broken JSON in processOrderMqtt() with no readable decision_id).
    Serial.printf("[MQTT] photometer_cmd rejected: %s\n", protocol::name(r));
    return;
  }

  // There is no "camera busy" guard any more: the photometer does not touch the
  // lamp, so a lit lamp does not get in the way of the measurement.

  if (strcmp(cmd.kind, "medir_ahora") == 0) {
    // Without calibration, same default as the light/on verification.
    const int exp = (currentLightExposure >= 0) ? (int)currentLightExposure : 100;
    const int gainValue = (currentLightExposure >= 0) ? (int)currentLightGain   : 0;
    // Total light only: it goes in raw_natural; raw_artificial stays null.
    float total = NAN;
    const bool valid = photometer::measureTotalLight(exp, gainValue, currentPhotoProfile, total);
    const float natural = total, artificial = NAN;
    char body[192];
    const size_t n = protocol::buildPhotometerMeasurementResult(body, sizeof(body),
        deviceId, cmd.request_id, natural, artificial, valid);
    if (n > 0) {
      net::Response& resp = httpResponse();
      net::postPhotometerResult(body, deviceToken, resp);
    }
    return;
  }

  // sweep_fuerte / sweep_debil: sweep of 6 exposures x 4 gains (24 cells),
  // with a SWEEP_MAX_TIME_MS time budget. A single GRAYSCALE
  // initialization (reconfigureGrayscale) and only registers per cell
  // (adjustExposure): reinitializing the camera 24 times would be much
  // slower and the sensor does not need it.
  static const int EXPOSURES[] = { 10, 50, 100, 200, 400, 800 };
  static const int GAINS[]    = { 0, 8, 16, 30 };
  static protocol::SweepCell cells[24];   // static for the same reason as `body`, further down
  size_t idx = 0;
  bool cameraOk = photometer::reconfigureGrayscale(EXPOSURES[0], GAINS[0]);
  const uint32_t sweepStart = millis();
  for (int g : GAINS) {
    for (int e : EXPOSURES) {
      float avg = NAN, pct = 100.0f;   // sentinel: "did not measure" (never NaN on the wire)
      if (cameraOk && (millis() - sweepStart) < SWEEP_MAX_TIME_MS) {
        photometer::adjustExposure(e, g);
        if (!photometer::measureMean(avg, pct)) { avg = NAN; pct = 100.0f; }
      }
      cells[idx++] = { e, g, avg, pct };
      yield();   // 24 back-to-back measurements: yield between each, do not block for too long
    }
  }
  photometer::restoreJpegWithProfile(currentPhotoProfile);   // ALWAYS, whatever happens

  // OWN buffer: JSON_OUTPUT_BUFFER (1 KB) falls short of the ~1.2-1.4 KB of
  // the 24-cell sweep.
  //
  // And STATIC, not on the stack. On the stack it really blew up on the board: this
  // function runs inside the PubSubClient callback, i.e. on the stack of the
  // loop() task (8 KB), on top of the whole MQTT chain and with the
  // camera restart and the 24 measurements below it. With 2 KB more there, the
  // board died with "Guru Meditation Error: Double exception" and a
  // corrupted trace — the signature of a stack overflow — and rebooted
  // without ever sending the grid. Static is safe here because this function is
  // not reentrant: a single thread (loop) runs it, and the result is sent
  // before returning.
  static char body[JSON_PHOTOMETER_SWEEP_BUFFER];
  const size_t n = protocol::buildPhotometerSweepResult(body, sizeof(body),
      cmd.kind, deviceId, cmd.request_id, cells, idx);
  if (n == 0) {
    Serial.println("[photometer] the sweep result did not fit; discarding it.");
    return;
  }
  net::Response& resp = httpResponse();
  net::postPhotometerResult(body, deviceToken, resp);
}

// ---------------------------------------------------------------------------
// On-demand photo — jardinero/{device_id}/photo_cmd
// ---------------------------------------------------------------------------
static void processPhotoOrderMqtt(const char* payload, size_t length) {
  protocol::PhotoCommand cmd;
  if (protocol::parsePhotoCommand(payload, length, cmd) != protocol::Result::OK) {
    Serial.println("[MQTT] photo_cmd rejected: invalid JSON or no request_id.");
    return;
  }

  // Same cycle as a normal reading: unconditional restart with the current profile and
  // discard frames. The lamp is NOT touched (it is infrared and there is no
  // flicker to measure): the photo is taken with it in whatever state it is in, and
  // `light_on_during_capture` reports that.
  photometer::restoreJpegWithProfile(currentPhotoProfile);
  camera::discardFrames(currentPhotoProfile.discard_frames);
  const bool realLightOrderInProgress = arms::light::isOn();

  size_t imageLength = 0;
  const char* image = camera::captureBase64(imageLength);

  if (!image) {
    char body[192];
    const size_t n = protocol::buildDeviceError(body, sizeof(body),
        nullptr, deviceId, cmd.request_id, "camera_unavailable");
    if (n > 0) {
      net::Response& resp = httpResponse();
      net::postPhotoResult(body, deviceToken, resp);
    }
    return;
  }

  // Same as measure(): the JSON with the image (~30-90 KB of base64) does not fit on
  // the stack; it goes out from a PSRAM buffer requested here, only when needed.
  uint8_t* psramBody = (uint8_t*)heap_caps_malloc(camera::JSON_BODY_MAX_BYTES,
                                                    MALLOC_CAP_SPIRAM);
  if (!psramBody) {
    Serial.println("[photo_cmd] no PSRAM for the body; discarding it.");
    return;
  }
  const size_t n = protocol::buildPhotoResult((char*)psramBody,
      camera::JSON_BODY_MAX_BYTES, deviceId, cmd.request_id, image,
      realLightOrderInProgress);
  if (n > 0) {
    net::Response& resp = httpResponse();
    net::postPhotoResult((char*)psramBody, deviceToken, resp);
  } else {
    Serial.println("[photo_cmd] the result could not be built; discarding it.");
  }
  heap_caps_free(psramBody);
}

// ---------------------------------------------------------------------------
// "Read now" — jardinero/{device_id}/read_cmd
//
// The MQTT callback ONLY validates and raises a flag with the request_id: the
// measurement (the DHT11 blocks for up to ~7 s) and the POST happen in loop(), in
// handleReadNow(). Only one pending request: if another arrives before the
// previous one is served, the LAST one stays (the app only waits for the last one; the
// old one would expire on the server anyway). A repeated order with the same
// request_id (QoS 1 may redeliver) is not served twice.
// ---------------------------------------------------------------------------
static bool     readNowPending = false;
static uint32_t readNowReceivedMs = 0;
static char     readNowId[protocol::MAX_REQUEST_ID] = "";
static char     readNowLastHandled[protocol::MAX_REQUEST_ID] = "";

static void processReadOrderMqtt(const char* payload, size_t length) {
  protocol::ReadCommand cmd;
  if (protocol::parseReadCommand(payload, length, cmd) != protocol::Result::OK) {
    Serial.println("[MQTT] read_cmd rejected: invalid JSON or request_id that is not a UUID v4.");
    return;
  }
  if (strcmp(cmd.request_id, readNowLastHandled) == 0) return;   // redelivery
  memcpy(readNowId, cmd.request_id, sizeof(readNowId));
  readNowReceivedMs = millis();
  readNowPending  = true;
}

// ---------------------------------------------------------------------------
// Control channel — jardinero/{device_id}/ctl_cmd
//
// `selftest` (rerun the self-test and upload one item per sensor and per arm), `config` (replace the
// configuration, persist it in NVS and apply it), `reboot` and `sensor_read` (reserved: `unsupported`).
//
// The MQTT callback ONLY validates (protocol/control.h) and leaves the order in a queue of 3; the work —measuring,
// writing to NVS, speaking HTTPS, rebooting— happens in loop() (handleControl). It ALWAYS answers via
// POST /api/device/ctl/result, with the same `request_id` and `kind`, before the server considers it
// expired (90 s): an order that has waited longer than CTL_EXPIRY_MS is dropped without an answer, because the
// server has already marked it failed and a late result would get a 409.
// ---------------------------------------------------------------------------
static protocol::NodeConfig nodeConfig = protocol::factoryConfig();

// Applies an ALREADY validated configuration: per-arm ceilings (never above the compiled one: each arm
// clips it), lamp parameters and probe calibration. It does not persist: that is the caller's job.
static void applyNodeConfig(const protocol::NodeConfig& c) {
  arms::pump::arm().setConfiguredCeiling(c.max_pump_s);
  arms::fan::arm().setConfiguredCeiling(c.max_fan_s);
  arms::light::setConfiguredCeiling(c.max_light_s);
  arms::light::setParams({ c.light_wait_ms, c.light_pause_ms, c.light_repetitions });
  sensors::setSoilCalibration(c.soil_dry, c.soil_wet);
  nodeConfig = c;
}

// `config_version` and `sensor_status` of EVERY /readings. A sensor the node does not have is not
// listed. Light only if there is calibration, and it is only considered broken if the CAMERA does not respond: a NaN because
// the measurement time budget was exceeded is not a fault (nothing is sent). The IR receiver does not go here: its pin does not
// allow telling "disconnected" from "idle" (see runSelftest) and polling it on every reading adds nothing.
static protocol::ExtrasReading readingExtras(const protocol::Reading& l,
                                                protocol::SensorStateEntry* states) {
  using protocol::SensorState;
  size_t n = 0;
  states[n++] = { "air_temp_hum",  sensors::airState() };
  states[n++] = { "soil_moisture", sensors::soilState() };
  const bool cameraOk = camera::available();
  states[n++] = { "camera", cameraOk ? SensorState::OK : SensorState::NO_RESPONSE };
  if (currentLightExposure >= 0) {
    if (!cameraOk)                         states[n++] = { "light", SensorState::NO_RESPONSE };
    else if (!isnan(l.light_raw_natural))  states[n++] = { "light", SensorState::OK };
    // camera alive and no measurement (budget exhausted or bad frame): no data, not "broken"
  }
  return { nodeConfig.version, states, n };
}

static constexpr size_t   CTL_QUEUE      = 3;
static constexpr uint32_t CTL_EXPIRY_MS = 60000;   // the server expires them at 90 s: leaves 30 s for a selftest (~8 s) and uploading the result (with its retry)
struct PendingCtlOrder {
  bool                 used;
  bool                 invalid;    // the configuration failed validation: answer `invalid`
  uint32_t             receivedMs;
  protocol::CtlCommand cmd;
};
static PendingCtlOrder ctlQueue[CTL_QUEUE];
// The latest request_ids seen: QoS 1 may redeliver and an order is not served twice.
static char   ctlSeen[4][protocol::MAX_REQUEST_ID];
static size_t ctlSeenNext = 0;

static bool ctlAlreadySeen(const char* id) {
  for (size_t i = 0; i < 4; i++) if (strcmp(ctlSeen[i], id) == 0) return true;
  return false;
}

static void processCtlOrderMqtt(const char* payload, size_t length) {
  protocol::CtlCommand cmd;
  const protocol::Result r = protocol::parseCtlCommand(payload, length, cmd);
  if (cmd.request_id[0] == '\0') {
    Serial.printf("[ctl] order dropped (%s): no v4 request_id, nobody to answer.\n", protocol::name(r));
    return;
  }
  if (cmd.type == protocol::KindCtl::NONE) {
    Serial.println("[ctl] order dropped: kind outside the closed list (the node does not guess).");
    return;
  }
  if (ctlAlreadySeen(cmd.request_id)) return;   // redelivery
  for (PendingCtlOrder& p : ctlQueue) {
    if (p.used) continue;
    p.used      = true;
    p.invalid   = (r != protocol::Result::OK);
    p.receivedMs = millis();
    p.cmd        = cmd;
    memcpy(ctlSeen[ctlSeenNext], cmd.request_id, sizeof(ctlSeen[0]));
    ctlSeenNext = (ctlSeenNext + 1) % 4;
    return;
  }
  // Queue full: the id is not remembered, so a redelivery or a server resend can get in.
  Serial.println("[ctl] queue full: order dropped.");
}

// Uploads the result. A network failure or a 5xx is retried once; a 4xx (e.g. 409 for expired) is not.
static bool uploadCtlResult(const char* body) {
  for (int attempt = 0; attempt < 2; attempt++) {
    net::Response& resp = httpResponse();
    net::postCtlResult(body, deviceToken, resp);
    if (resp.status >= 200 && resp.status < 300) return true;
    Serial.printf("[ctl] /ctl/result: status=%d code=%s%s.\n", resp.status, resp.code,
                  resp.failure_network ? " (network)" : "");
    if (!isRetryable(resp)) return false;
    delay(1500);
  }
  return false;
}

// Fills in an element: ok if the verdict is OK. `k1`/`k2`: the measurement, with its key (NAN is not sent).
static protocol::DiagElement sensorElement(const char* type, protocol::SensorState state, protocol::DiagReason reason,
                                              const char* k1 = nullptr, float v1 = NAN,
                                              const char* k2 = nullptr, float v2 = NAN) {
  protocol::DiagElement e{};
  e.type   = type;
  e.ok     = (state == protocol::SensorState::OK);
  e.reason = e.ok ? protocol::DiagReason::NONE : reason;
  if (k1 && !isnan(v1)) { e.sample.key[e.sample.n] = k1; e.sample.value[e.sample.n++] = v1; }
  if (k2 && !isnan(v2)) { e.sample.key[e.sample.n] = k2; e.sample.value[e.sample.n++] = v2; }
  return e;
}

// An arm the node EXECUTED and cannot verify (there is no electrical measurement): `ok:true, unverified`. If it is
// not installed or operational, `ok:false, error`. NOTHING is actuated: neither the lamp nor any arm.
static protocol::DiagElement armElement(const char* type, bool operational) {
  protocol::DiagElement e{};
  e.type   = type;
  e.ok     = operational;
  e.reason = operational ? protocol::DiagReason::UNVERIFIED : protocol::DiagReason::ERROR;
  return e;
}

// Reruns the selfTest() checks: one element per sensor and per arm. Blocks for up to ~8 s
// (the DHT11, if it does not answer, exhausts its retries). Criteria:
//   · DHT11: responds and is within range (impossible frame = out_of_range; silence = no_response).
//   · soil probe: ADC stuck at 4095 = disconnected, stuck at 0 = short; the raw value goes in `sample.raw`.
//   · photometer and camera: the camera responds (the photometer, with calibration, also measures).
//   · IR receiver: the pin is not low at rest (`unverified`: it cannot tell a disconnected module).
static size_t runSelftest(const char* requestId, char* body, size_t capacity) {
  using protocol::SensorState;
  using protocol::DiagReason;
  protocol::DiagElement sensorElements[5];
  size_t ns = 0;

  const sensors::DiagSensor air = sensors::diagnoseAir();
  sensorElements[ns++] = sensorElement("air_temp_hum", air.state, air.reason, "temp", air.a, "hum", air.b);

  const sensors::DiagSensor soil = sensors::diagnoseSoil();
  sensorElements[ns++] = sensorElement("soil_moisture", soil.state, soil.reason,
                              "raw", soil.raw >= 0 ? (float)soil.raw : NAN, "value", soil.a);

  const bool cameraOk = camera::available();
  if (!cameraOk) {
    sensorElements[ns++] = sensorElement("light", SensorState::NO_RESPONSE, DiagReason::NO_RESPONSE);
  } else if (currentLightExposure >= 0) {
    float rawNatural = NAN, rawArtificial = NAN;   // TOTAL light, without touching the lamp
    sensors::measurePhotometer(currentLightExposure, currentLightGain, currentPhotoProfile, rawNatural, rawArtificial);
    sensorElements[ns++] = sensorElement("light", isnan(rawNatural) ? SensorState::NO_RESPONSE : SensorState::OK,
                                DiagReason::NO_RESPONSE, "raw", rawNatural);
  } else {
    // Without calibration there is nothing to check: the camera responds. The server reports that calibration is missing.
    sensorElements[ns++] = sensorElement("light", SensorState::OK, DiagReason::NONE);
  }
  sensorElements[ns++] = sensorElement("camera", cameraOk ? SensorState::OK : SensorState::NO_RESPONSE, DiagReason::NO_RESPONSE);
  // IR receiver: the pin has internal pull-up/pull-down resistors, but they are no use for telling whether the module
  // is there: with a pull-up an empty pin also reads HIGH, and with a pull-down the divider with the module's internal
  // pull-up (~30 kohm vs ~45 kohm) leaves ~2 V, below VIH (~2.5 V): a good module would come out "down". So HIGH at rest
  // = `ok:true, unverified` (amber: it cannot be checked by itself), LOW = `ok:false, no_response`. The real test is
  // with the module disconnected (bench).
  {
    protocol::DiagElement e{};
    e.type = "ir_receiver";
    e.ok = arms::ir::receiverOk();
    e.reason = e.ok ? DiagReason::UNVERIFIED : DiagReason::NO_RESPONSE;
    sensorElements[ns++] = e;
  }

  const protocol::DiagElement armElements[] = {
    armElement("light", arms::light::installed()),
    armElement("fan",   arms::fan::arm().operational()),
    armElement("valve", arms::pump::arm().operational()),
  };
  return protocol::buildSelftestResult(body, capacity, deviceId, requestId, sensorElements, ns,
                                               armElements, sizeof(armElements) / sizeof(armElements[0]));
}

// One order per pass of loop(), the oldest first. Waits for MONITORING (token and WiFi/NTP are already there).
static void handleControl() {
  if (state != State::MONITORING) return;
  PendingCtlOrder* oldest = nullptr;
  const uint32_t now = millis();
  for (PendingCtlOrder& p : ctlQueue) {
    if (!p.used) continue;
    if (!oldest || (uint32_t)(now - p.receivedMs) > (uint32_t)(now - oldest->receivedMs)) oldest = &p;
  }
  if (!oldest) return;
  const PendingCtlOrder o = *oldest;
  oldest->used = false;

  if ((uint32_t)(now - o.receivedMs) > CTL_EXPIRY_MS) {
    Serial.printf("[ctl] %s expired before it could be served; dropping it.\n", protocol::kindName(o.cmd.type));
    return;
  }
  Serial.printf("[ctl] %s request_id=%s\n", protocol::kindName(o.cmd.type), o.cmd.request_id);

  static char body[JSON_OUTPUT_BUFFER];   // off the stack (not reentrant: see httpResponse)
  size_t n = 0;
  bool restart = false;
  switch (o.cmd.type) {
    case protocol::KindCtl::SELFTEST:
      n = runSelftest(o.cmd.request_id, body, sizeof(body));
      if (n == 0) n = protocol::buildCtlResult(body, sizeof(body), deviceId, o.cmd.request_id,
                                                       protocol::KindCtl::SELFTEST, "error");
      break;

    case protocol::KindCtl::CONFIG:
      if (o.invalid) {
        // All or nothing: nothing is applied or saved from a configuration that is not valid.
        Serial.println("[config] invalid snapshot: nothing is applied.");
        n = protocol::buildCtlResult(body, sizeof(body), deviceId, o.cmd.request_id,
                                             protocol::KindCtl::CONFIG, "invalid");
      } else if (useNvs && !store::saveNodeConfig(o.cmd.config)) {
        // Without persisting it is not applied: that way what the node reports in /readings is what survives a reboot.
        Serial.println("[config] could not save to NVS: not applied.");
        n = protocol::buildCtlResult(body, sizeof(body), deviceId, o.cmd.request_id,
                                             protocol::KindCtl::CONFIG, "error");
      } else {
        applyNodeConfig(o.cmd.config);
        Serial.printf("[config] version %ld applied.\n", (long)o.cmd.config.version);
        n = protocol::buildConfigResult(body, sizeof(body), deviceId, o.cmd.request_id,
                                                o.cmd.config.version);
      }
      break;

    case protocol::KindCtl::REBOOT:
      // First of all, the pump and fan off (and their deferred ACK out): a reboot in the middle of a
      // pulse would leave them LOW anyway (setup() forces it), but this way the server does not wait for a pulse
      // end that is never going to arrive.
      arms::pump::arm().stop();
      arms::fan::arm().stop();
      arms::pump::arm().update();
      arms::fan::arm().update();
      publishPulseEnds();
      n = protocol::buildCtlResult(body, sizeof(body), deviceId, o.cmd.request_id,
                                           protocol::KindCtl::REBOOT, nullptr);
      restart = true;
      break;

    case protocol::KindCtl::SENSOR_READ:
    default:
      // Reserved: this firmware does not implement it and says so, instead of leaving the server waiting.
      n = protocol::buildCtlResult(body, sizeof(body), deviceId, o.cmd.request_id,
                                           o.cmd.type, "unsupported");
      break;
  }

  if (n > 0) uploadCtlResult(body);
  else       Serial.println("[ctl] the result could not be built; no answer sent.");

  if (restart) {
    // The answer already went out (or failed irrecoverably): now it is time. A lamp with a timer recovers it from NVS.
    Serial.println("[ctl] rebooting by server order.");
    network::mqtt::disconnect();
    delay(300);   // let Serial flush and the socket close
    ESP.restart();
  }
}

// ---------------------------------------------------------------------------
// OTA — client with the FOUR protections
//
// PROTECTION 1 (verifyRollbackLater) is at the very top of the file, before
// anything else: it has to exist from the moment the linker resolves
// symbols, not just "at setup() time".
// ---------------------------------------------------------------------------

// Set by armHardConfirmationLimit() (first line of setup(), before
// Serial.begin(): see there for the reason) if the running image booted
// PENDING_VERIFY. From then on, checkConfirmationDeadline() (first line
// of loop()) and handshake() use it to decide when to revert or confirm.
static bool     imagePendingConfirmation = false;
static uint32_t otaStartMs              = 0;
static uint32_t otaLastReadableResponseMs = 0;
// ABSOLUTE LIMIT timer: runs on the esp_timer task, not on loopTask, so a
// hung loop() (e.g. in setup() or blocked inside a network call) does not stop it — it is the only way
// to truly guarantee the 15 min maximum.
static esp_timer_handle_t otaConfirmationTimer = nullptr;

// PROTECTION 2 — reject a new OTA if the running image is still
// PENDING_VERIFY. Update.h (Updater.cpp) does NOT call esp_ota_begin/write/end,
// so that state is never checked automatically: it has to be looked at by hand BEFORE
// Update.begin() (see also the redundant check inside
// ota::startOta(), defense in depth).
static bool otaAllowed() {
  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
      state == ESP_OTA_IMG_PENDING_VERIFY) {
    return false;
  }
  return true;
}

// PROTECTION 3 — reject a version <= the one running. Do not trust that the
// backend will never resend an old release.
static bool isNewerVersion(const char* announced) {
  return ota::compareVersion(announced, FW_VERSION) > 0;
}

enum class OtaResult { OK, REJECTED_PENDING_VERIFY, REJECTED_OLD_VERSION, ERROR };

// Applies protections 2 and 3 IN ORDER and, if both pass, triggers the
// download. During the download nobody runs arms::light::update() until
// loop() regains control. That used to be handled by turning the lamp off; now there is no need to emit
// anything: the lamp timer is stored in NVS with its deadline in real time, and
// after the OTA reboot decideStartup() re-arms or fulfills it. If
// ota::startOta() succeeds, ESP.restart() — it does not return; the success
// `return` is unreachable in practice.
static OtaResult tryStartOta(const char* version, const char* url,
                                       const char* sha256) {
  if (!otaAllowed()) return OtaResult::REJECTED_PENDING_VERIFY;
  if (!isNewerVersion(version)) return OtaResult::REJECTED_OLD_VERSION;

  if (ota::startOta(url, version, sha256, deviceToken)) return OtaResult::OK;
  return OtaResult::ERROR;
}

// Real confirmation of the image: after a recognized /hello with the new
// version — never automatic. The PAIRED/TOKEN_DELIVERED response to /hello
// IS already that confirmation: the body this node sent carried FW_VERSION
// (its own, the "new" one if it is PENDING_VERIFY), and recognized:true is the
// backend recognizing it — /hello does not echo the received version back
// (HelloResponse has no such field), so there is nothing else to compare.
//
// OTA_TEST_NO_CONFIRM: the test binary of the USB script
// that must NEVER confirm, to demonstrate that it rolls back by itself after
// 180 s (or, at most, 15 min) without touching the cable.
static void confirmOtaImageIfPending() {
  if (!imagePendingConfirmation) return;
#if defined(OTA_TEST_NO_CONFIRM)
  Serial.println("[OTA] OTA_TEST_NO_CONFIRM: skipping the confirmation on purpose.");
  return;
#else
  esp_ota_mark_app_valid_cancel_rollback();
  if (otaConfirmationTimer) {
    esp_timer_stop(otaConfirmationTimer);
    esp_timer_delete(otaConfirmationTimer);
    otaConfirmationTimer = nullptr;
  }
  imagePendingConfirmation = false;
  Serial.println("[OTA] image confirmed: esp_ota_mark_app_valid_cancel_rollback().");
#endif
}

// Callback of the ABSOLUTE LIMIT timer: a single
// reboot is enough, the bootloader rolls back by itself when an
// image is still PENDING_VERIFY.
static void onOtaMaxDeadlineExhausted(void* /*context*/) { esp_restart(); }


// Arms the absolute 15 min limit if the running image is PENDING_VERIFY.
// First line of setup() after forcing the motor pins LOW, BEFORE Serial.begin() and anything else:
// if the image hangs inside setup() or is
// blocked in a network call, loop() may never run again,
// so the limit cannot depend on loop() checking it — hence the
// esp_timer, which runs on its own task. No Serial.println() in here
// on purpose: the UART is not initialized yet.
static void armHardConfirmationLimit() {
  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) != ESP_OK ||
      state != ESP_OTA_IMG_PENDING_VERIFY) {
    return;   // image already confirmed, or a normal boot with no OTA involved
  }

  imagePendingConfirmation = true;
  otaStartMs = millis();
  otaLastReadableResponseMs = otaStartMs;   // starts as if it had "just responded"

  static const esp_timer_create_args_t args = { onOtaMaxDeadlineExhausted, nullptr,
                                                ESP_TIMER_TASK, "ota_max_deadline", true };
  if (esp_timer_create(&args, &otaConfirmationTimer) == ESP_OK) {
    esp_timer_start_once(otaConfirmationTimer,
                         (uint64_t)OTA_CONFIRM_DEADLINE_MAX_MS * 1000ULL);
  }

  // No hung-loop() watchdog, on purpose: see config.h, right below
  // OTA_CONFIRM_DEADLINE_MAX_MS. A hung loop() is covered by this same limit.
}

// RENEWABLE 180 s window, FAST path for "boots but never reaches the
// server": FIRST LINE of loop() — NEVER behind
// any `return` conditioned on network::connected()/networkNotFound()/state
// (a node ALREADY paired whose new-image WiFi fails to connect would hang forever
// in the `if (!network::connected())` below if this lived after it — the most
// serious of the safety issues). The absolute 15 min limit is NOT checked here (the esp_timer
// above does it, independent of loop()); having ota::confirmOta() look at it
// too is a cheap second layer, not a substitute.
static void checkConfirmationDeadline() {
  if (!imagePendingConfirmation) return;

  const ota::OtaState r = ota::confirmOta(millis() - otaStartMs,
                                             millis() - otaLastReadableResponseMs);
  if (r == ota::OtaState::REVERT) {
    esp_ota_mark_app_invalid_rollback_and_reboot();   // does not return
  }
}

static void processOtaOrderMqtt(const char* payload, size_t length) {
  protocol::OtaCommand cmd;
  const protocol::Result r = protocol::parseOtaCommand(payload, length, cmd);

  const char* result = "error";
  const char* version   = "";
  if (r != protocol::Result::OK) {
    result = "rejected_malformed";
    Serial.printf("[MQTT] ota_cmd rejected: %s\n", protocol::name(r));
  } else {
    version = cmd.version;
    switch (tryStartOta(cmd.version, cmd.url, cmd.sha256)) {
      case OtaResult::OK:                        result = "ok"; break;
      case OtaResult::REJECTED_PENDING_VERIFY:  result = "rejected_pending_verify"; break;
      case OtaResult::REJECTED_OLD_VERSION:   result = "rejected_old_version"; break;
      case OtaResult::ERROR:                     result = "error"; break;
    }
  }

  // Immediate ACK (queued, not success — real success arrives via the next
  // /hello). If tryStartOta() really succeeded,
  // ESP.restart() already cut in before reaching here: this publish only
  // happens in the cases that do NOT reboot.
  char body[160];
  const size_t n = protocol::buildOtaAck(body, sizeof(body), deviceId,
                                              version, result);
  if (n > 0) network::mqtt::publishOtaAck(body, n);
}

// ---------------------------------------------------------------------------
// Server settings — shared by the PAIRED and TOKEN_DELIVERED /hello branches and by /readings:
// photometer calibration, photo profile, and the BACKUP channel for
// firmware updates (the immediate one is MQTT ota_cmd; a
// node that missed it picks it up here on its next /hello or /readings). It only
// persists to NVS what actually changed. The `light_brightness` coming down from the
// server is still accepted and stored (the protocol does not retire it yet)
// but no longer acts: the infrared lamp has no brightness of its own.
// ---------------------------------------------------------------------------
static void applyServerSettings(bool exposurePresent, int exposure, int gain,
                                   uint8_t brightness, const protocol::PhotoProfile& profile,
                                   const protocol::FirmwareUpdate& fw) {
  const int32_t newExposure = exposurePresent ? (int32_t)exposure : -1;
  const int32_t newGain   = exposurePresent ? (int32_t)gain   : 0;
  const bool changePhotometer = (newExposure != currentLightExposure) ||
                              (newGain != currentLightGain) ||
                              (brightness != currentServerBrightness);
  if (changePhotometer) {
    currentLightExposure = newExposure;
    currentLightGain   = newGain;
    currentServerBrightness = brightness;
    if (useNvs) store::savePhotometer(currentLightExposure, currentLightGain,
                                           currentServerBrightness);
  }

  const bool changeProfile =
      profile.discard_frames != currentPhotoProfile.discard_frames ||
      profile.wb_mode        != currentPhotoProfile.wb_mode ||
      profile.saturation     != currentPhotoProfile.saturation ||
      profile.jpeg_quality   != currentPhotoProfile.jpeg_quality ||
      strcmp(profile.frame_size, currentPhotoProfile.frame_size) != 0;
  if (changeProfile) {
    currentPhotoProfile = profile;
    if (useNvs) store::savePhotoProfile(currentPhotoProfile);
  }

  if (fw.exists) {
    Serial.printf("[OTA] update pending via the backup channel: %s\n", fw.version);
    // No ACK to send here (there is no request_id/ota_cmd involved): if
    // it starts, ESP.restart() cuts in before returning; if it fails, it is retried
    // on the next /hello or /readings as long as the backend keeps
    // announcing it.
    tryStartOta(fw.version, fw.url, fw.sha256);
  }
}

// ---------------------------------------------------------------------------
// HANDSHAKE — POST /api/device/hello
// ---------------------------------------------------------------------------
// pairingCodeRuntime/pairingCodeDiscarded/pairingFromPortal are resolved in
// resolveCredentials() (above): they may come from the development shortcut
// (secrets.h: PAIRING_CODE) or from the portal (NVS). If the backend rejects it with
// PAIRING_CODE_INVALID, it is discarded and not resent: that is not a brand
// rejection, but insisting on the same expired code goes nowhere either --
// and if it came from the portal, the node goes back to it so the
// user can enter a new one (see the ERROR_BACKEND branch below).
//
// Goes back to the portal when many CONSECUTIVE /hello attempts did not get even
// a readable response from the backend (see consecutiveHandshakeNoServerAttempts,
// above). Same pattern as the PAIRING_CODE_INVALID branch below:
// closes any live MQTT/TLS session before the portal
// switches the WiFi mode to AP_STA, saves the reason in NVS so portal.cpp
// can show it, and does not return.
static void fallBackToPortalOnServerUnreachable() {
  Serial.println("[HANDSHAKE] many consecutive attempts without a readable response from the "
                  "server. Returning to the portal.");
  store::savePortalReason(store::SERVER_UNREACHABLE_REASON);
  network::mqtt::disconnect();
  network::portal::run(deviceId);   // does not return
}

static void handshake() {
  static char body[JSON_OUTPUT_BUFFER];   // off the stack (not reentrant: see httpResponse)
  const char* code = (pairingCodeRuntime[0] != '\0' && !pairingCodeDiscarded)
                          ? pairingCodeRuntime : nullptr;
  const size_t n = protocol::buildHello(body, sizeof(body), deviceId,
                                             BRAND_KEY, FW_VERSION, code);
  if (n == 0) {
    Serial.println("[HANDSHAKE] the /hello body did not fit in the buffer.");
    applyBackoff();
    return;
  }

  net::Response& resp = httpResponse();
  net::postHello(body, resp);

  if (resp.failure_network) {
    Serial.println("[HANDSHAKE] network failure talking to /hello. Retrying with backoff.");
    if (useNvs && !nodeAlreadyPaired) {
      consecutiveHandshakeNoServerAttempts++;
      if (consecutiveHandshakeNoServerAttempts >= HANDSHAKE_NO_SERVER_LIMIT) {
        fallBackToPortalOnServerUnreachable();
        return;
      }
    }
    applyBackoff(resp);
    return;
  }

  protocol::HelloResponse rh;
  if (protocol::parseHelloResponse(resp.body, resp.length, rh) != protocol::Result::OK) {
    Serial.printf("[HANDSHAKE] unreadable /hello response (HTTP %d): %s\n",
                  resp.status, resp.body);
    if (useNvs && !nodeAlreadyPaired) {
      consecutiveHandshakeNoServerAttempts++;
      if (consecutiveHandshakeNoServerAttempts >= HANDSHAKE_NO_SERVER_LIMIT) {
        fallBackToPortalOnServerUnreachable();
        return;
      }
    }
    applyBackoff(resp);
    return;
  }

  // There was a readable response: whatever the branch, it WAS possible to talk to
  // the server -- the counter above is only for "did not even answer
  // something understandable", not for "answered something unwelcome".
  consecutiveHandshakeNoServerAttempts = 0;

  // Every READABLE /hello response renews the 180 s OTA confirmation
  // window, so that a backend that is slow to come up after a deployment is not
  // mistaken for firmware that cannot reach anything. Same exact point where the
  // counter above is reset, and for the same reason.
  if (imagePendingConfirmation) otaLastReadableResponseMs = millis();

  switch (rh.branch) {
    case protocol::HelloBranch::INVALID_BRAND:
      // (a) 403 BRAND_INVALID — the ONLY terminal state in the whole
      // protocol. The brand_key lives in secrets.h and does not change by itself:
      // retrying would be hammering the API against something that will never work.
      Serial.println("[HANDSHAKE] BRAND_INVALID: this node is not of the brand. Stopped.");
      ui::setState(ui::LedState::ERROR);   // solid red: terminal failure, no way back
      state = State::STOPPED;
      return;

    case protocol::HelloBranch::UNPAIRED: {
      // (b) Valid brand, no plant yet. This is NOT an error: it is the state of
      // every freshly flashed kit. The node sleeps retry_after_s and calls
      // again, indefinitely — treating it as a failure would leave the kit dead.
      ui::setState(ui::LedState::UNPAIRED);   // solid green: WiFi is up, no plant yet
      const uint32_t waitS = rh.retry_after_s ? rh.retry_after_s : 300;
      Serial.printf("[HANDSHAKE] valid brand, not paired yet. Retrying in %lu s.\n",
                    (unsigned long)waitS);
      scheduleInMs(waitS * 1000UL);
      return;   // stays in HANDSHAKE
    }

    case protocol::HelloBranch::PAIRED:
      Serial.println("[HANDSHAKE] paired. The device_token is already the right one.");
      // blinking amber, NOT solid blue yet: paired is not the same as
      // "operational and verified" -- SELF_TEST (selfTest(), below) still
      // has to declare which sensors really respond and send the
      // first full reading with photo. OPERATIONAL is reserved for when
      // that test really PASSES (see measure()), not for the moment the
      // backend confirms the pairing.
      ui::setState(ui::LedState::CONNECTING);
      nodeAlreadyPaired = true;
      // The pairing succeeded: a notice of an earlier failure (portal.cpp)
      // no longer applies here -- it is cleared so the next time someone
      // sees the portal (e.g. after the held button) they do not confuse it with a
      // failure of THIS attempt.
      if (useNvs) store::savePortalReason("");
      applyInterval(rh.next_interval_min);
      applyServerSettings(rh.light_exposure_present, rh.light_exposure, rh.light_gain,
                            rh.light_brightness, rh.camera_profile, rh.firmware_update);
      // Real confirmation, after a recognized /hello — never
      // automatic. This PAIRED response already is one.
      confirmOtaImageIfPending();
      resetHttpBackoff();
      state = State::SELF_TEST;
      scheduleInMs(0);
      return;

    case protocol::HelloBranch::TOKEN_DELIVERED:
      // (d) Redemption of the pairing_code: the only branch that hands out a device_token.
      strncpy(deviceToken, rh.device_token, sizeof(deviceToken) - 1);
      deviceToken[sizeof(deviceToken) - 1] = '\0';
      network::mqtt::setOwnCredential(deviceToken);   // the broker already has the new user
      Serial.println("[HANDSHAKE] pairing_code redeemed: new token received.");
      // Same reason as the PAIRED branch above: blinking amber
      // until SELF_TEST + the first reading really confirm that the
      // node works, not solid blue just for having paired.
      ui::setState(ui::LedState::CONNECTING);
      nodeAlreadyPaired = true;
      if (useNvs) {
        // The node saves it to NVS and never sends the
        // pairing_code again. The pairing_code itself is no longer useful for
        // anything (the backend already burned it) -- it is cleared along with the token.
        store::saveDeviceToken(deviceToken);
        store::clearPairingCode();
        // See the same clearing in the PAIRED branch, above: the pairing
        // succeeded, so any reason from an earlier failure stops
        // applying.
        store::savePortalReason("");
      }
      // In the development shortcut (useNvs == false) this should never
      // happen: secrets.h already brings DEVICE_TOKEN and does not send a pairing_code. If
      // it happened anyway (e.g. trying PAIRING_CODE by hand), the new
      // token lives only in RAM -- a reboot reads the one from secrets.h again.
      pairingCodeRuntime[0] = '\0';
      applyInterval(rh.next_interval_min);
      applyServerSettings(rh.light_exposure_present, rh.light_exposure, rh.light_gain,
                            rh.light_brightness, rh.camera_profile, rh.firmware_update);
      confirmOtaImageIfPending();
      resetHttpBackoff();
      state = State::SELF_TEST;
      scheduleInMs(0);
      return;

    case protocol::HelloBranch::ERROR_BACKEND:
    default:
      // Any other `code` (e.g. 403 PAIRING_CODE_INVALID, 429
      // RATE_LIMITED, 500 INTERNAL...) is NOT a brand rejection: the
      // node stays alive and retries with the normal backoff.
      if (strcmp(rh.code, "PAIRING_CODE_INVALID") == 0) {
        pairingCodeDiscarded = true;
        if (pairingFromPortal) {
          // The code came from the portal: expired or burned, there is no fix
          // from here (definitive, but NOT terminal) -- instead of
          // waiting for one that will never arrive on its own (UNPAIRED
          // with no pairing_code involved), it goes back to the portal so the
          // user can enter a new one. The stored WiFi is NOT touched: it is
          // still valid.
          Serial.println("[HANDSHAKE] pairing_code invalid/expired: returning to the portal to ask for a new one.");
          store::savePortalReason(store::CODE_REJECTED_REASON);
          store::clearPairingCode();
          // network::mqtt::begin() already ran in setup() (with the broker
          // credentials, independent of the pairing_code) and network::mqtt::update()
          // has been running on every pass of loop() since there is WiFi,
          // so a live MQTT/TLS session may exist here even if the node
          // never got paired (see net/mqtt_client.h): it is
          // closed BEFORE the portal switches the WiFi mode to AP_STA.
          network::mqtt::disconnect();
          network::portal::run(deviceId);   // does not return
          return;
        }
      }
      Serial.printf("[HANDSHAKE] backend error (HTTP %d, code=%s). Retrying with backoff.\n",
                    resp.status, rh.code);
      applyBackoff(resp);
      return;
  }
}

// ---------------------------------------------------------------------------
// SELF_TEST — POST /api/device/capabilities
// ---------------------------------------------------------------------------
static void selfTest() {
  // Exercises the sensors once to find out what really responds right now;
  // the result itself is discarded, only airPresent() and
  // soilPresent() matter.
  (void)sensors::readAll(network::ntp::epoch());

  const protocol::SensorInfo sensorsInfo[] = {
    { "air_temp_hum",  "DHT11",             sensors::airPresent(),  nullptr },
    { "soil_moisture", "capacitive_v1.2",   sensors::soilPresent(), nullptr },
    // Light is measured with the camera, not with an LDR (the pin map has
    // no pin for one). The hardware is there, but light.cpp still
    // returns NAN on purpose until calibrated on site — hence
    // ok=false. The unit IS already declared as "luma": it is the right one for
    // when it gets calibrated, so this self-test will not change that day.
    { "light", CAMERA_MODEL "_luma", false, "luma" },
    // The vision consumed by the server's image analysis: a SEPARATE row from
    // `light` even though it is the same physical chip, with its own `ok` — the
    // image driver can die without touching the photometer calibration,
    // and vice versa. `ok` is the REAL result of camera::begin() in setup(),
    // not a fixed value: if the camera did not respond, the self-test declares it.
    { "camera", CAMERA_MODEL, camera::available(), nullptr },
    // The infrared receiver on IO15: no unit. With it the node learns the
    // buttons of the lamp's remote.
    { "ir_receiver", "IR_38kHz", arms::ir::receiverOk(), nullptr },
  };
  constexpr size_t N_SENSORS = sizeof(sensorsInfo) / sizeof(sensorsInfo[0]);

  // `ok` is the REAL result of arms::light::installed() (does the active pinout
  // define PIN_IR_TX?), not a fixed value -- same criterion as camera::available()
  // above. armRegistry is the SAME source that processOrderMqtt() uses to
  // decide "not_installed": one list, not two that could diverge.
  const bool lightOk = arms::light::installed();
  armRegistry.add("light", arms::light::CHANNEL, lightOk, lightOk);

  // `fan` and `valve`: without an electrical measurement the node cannot know if the
  // motor spins; "ok" means the pin is defined and the hardware timer
  // exists. The server shows it in amber (`unverified`) until the
  // human verdict of the selftest.
  const bool fanOk  = arms::fan::arm().operational();
  const bool pumpOk = arms::pump::arm().operational();
  armRegistry.add("fan",   arms::fan::arm().channel(), arms::fan::arm().installed(), fanOk);
  armRegistry.add("valve", arms::pump::arm().channel(),      arms::pump::arm().installed(),      pumpOk);

  const protocol::ArmInfo armsInfo[] = {
    { "light", arms::light::CHANNEL, lightOk },
    { "fan",   arms::fan::arm().channel(), fanOk },
    { "valve", arms::pump::arm().channel(),      pumpOk },
  };
  constexpr size_t N_ARMS = sizeof(armsInfo) / sizeof(armsInfo[0]);

  static char body[JSON_OUTPUT_BUFFER];   // off the stack (not reentrant: see httpResponse)
  const size_t n = protocol::buildCapabilities(body, sizeof(body), deviceId,
                                                     FW_VERSION, sensorsInfo, N_SENSORS,
                                                     armsInfo, N_ARMS,
                                                     // the features this node understands (`ctl`).
                                                     protocol::NODE_FEATURES, protocol::N_NODE_FEATURES);
  if (n == 0) {
    Serial.println("[SELF_TEST] the /capabilities body could not be built.");
    applyBackoff();
    return;
  }

  net::Response& resp = httpResponse();
  net::postCapabilities(body, deviceToken, resp);

  if (resp.failure_network) {
    Serial.println("[SELF_TEST] network failure talking to /capabilities. Retrying with backoff.");
    applyBackoff(resp);
    return;
  }

  if (resp.status >= 200 && resp.status < 300) {
    // In addition to the interval (up to 2880), the next_read_at/next_photo_at cadences.
    protocol::CapabilitiesResponse rc;
    if (protocol::parseCapabilitiesResponse(resp.body, resp.length, rc) == protocol::Result::OK) {
      applyInterval(rc.next_interval_min);
      adoptDeadlines(rc.next_read_at, rc.next_photo_at);
    }
    Serial.println("[SELF_TEST] capabilities accepted. MONITORING starts.");
    // The backend ALREADY knows how many sensors and arms this node has -- before
    // the app draws the "plant created" screen. The other half of the
    // power-on test is missing: the first real reading, with a
    // photo, RIGHT NOW (scheduleInMs(0), not after monitoringIntervalMin).
    // testOnPending is still true from its initial value: measure()
    // uses it to avoid staying silent for half an hour if that first reading fails.
    resetHttpBackoff();
    state = State::MONITORING;
    scheduleInMs(0);
    return;
  }

  // There is no "partial self-test": without it the DB does not know which sensors/arms
  // the node has. It retries with backoff instead of advancing blindly,
  // retryable or not — the payload is the same until the next boot, and
  // hammering the API without waiting would be worse than taking a bit longer to start.
  Serial.printf("[SELF_TEST] %d code=%s: retrying with backoff.\n", resp.status, resp.code);
  applyBackoff(resp);
}

// ---------------------------------------------------------------------------
// MONITORING — periodic POST /api/device/readings
// ---------------------------------------------------------------------------
static protocol::Reading currentReading;
static bool               hasPendingReading = false;
// true from the moment SELF_TEST accepts /capabilities until the FIRST reading
// of MONITORING (the real power-on test: all sensors + photo)
// is confirmed by the backend with a 2xx. While it is
// true, a rejection of that reading -- whether retryable (network/5xx, which was ALREADY
// retried quickly before) or definitive (400/401/403/404/
// 409/413/422, which the protocol says to discard and wait for the next NORMAL
// interval) -- is also retried soon instead of waiting for
// monitoringIntervalMin (30 min by default, config.h): someone who has just
// paired their first plant is staring at the screen waiting to see
// SOMETHING, and those 30 min of silence are exactly the failure this behavior
// addresses (see the big comment at the end of this function). The
// behavior of ROUTINE readings (with this flag already false) is unchanged:
// a definitive rejection is discarded without accumulating backoff, as the protocol asks.
//
// Starts true, not false: the ONLY path to MONITORING is
// SELF_TEST succeeding (selfTest(), above), so the first pass through
// here on ANY boot is always that power-on test -- nobody has to
// activate it by hand.
static bool testOnPending = true;
// The photo of THIS reading: captured once, together with reading_id, and
// reused on all retries (same reason as reading_id). The
// pointer lives in camera.cpp's static buffer: it remains valid
// as long as camera::captureBase64() is not called again, and that only happens
// when the NEXT reading starts.
static const char* imageB64Pending = nullptr;
static size_t       imageB64Length = 0;
// If THIS photo coincided with a REAL `light on` order in progress, it is
// sent anyway but flagged — not null, not a second attempt, but the new
// field the app/AI need so as not to "correct" with wb_mode/saturation
// something that is actually the lamp deliberately on.
static bool lightOnDuringCapturePending = false;

static void measure() {
  if (!hasPendingReading) {
    // New reading: new reading_id, ONCE, reused on all
    // retries of THIS same reading — generating a different one on each
    // retry would lose the backend's idempotency protection.
    protocol::initialize(currentReading);
    // loop() already checked network::ntp::synced() before letting it get
    // here (real ts_device, not a fixed 0).
    currentReading = sensors::readAll(network::ntp::epoch());
    char uuid[protocol::MAX_READING_ID];
    generateUuidV4(uuid);
    protocol::setReadingId(currentReading, uuid);
    printReading(currentReading);

    // --- State machine of one reading: photo <-> photometer -----
    // 1. Camera restart at the START of each cycle, unconditional, BEFORE
    // touching anything else -- an error path between measuring light and the
    // photo must not leave the sensor in manual mode indefinitely
    // (the node does not use deep sleep, so only a real reboot would
    // fix it otherwise).
    photometer::restoreJpegWithProfile(currentPhotoProfile);
    // Does this reading carry a photo? Always yes unless the server has given a separate daily photo
    // (interval >= 8 h) and this is a next_read_at measurement: then it goes without an image
    // (a reading without an image is accepted and stored). The power-on test
    // (the first one after boot) always carries a photo.
    const bool withPhoto = nextReadingWithPhoto || testOnPending;
    // 2. Discard discard_frames frames, with AWB/AEC on automatic —
    // different from the photometer discard (fixed exposure).
    if (withPhoto) camera::discardFrames(currentPhotoProfile.discard_frames);
    // 3. The lamp is NOT touched (it is infrared, with no
    // millisecond control). If the node has it on because of an order, that photo is
    // taken anyway and flagged instead of being left out.
    lightOnDuringCapturePending = withPhoto && arms::light::isOn();

    // 4. Photo of the plant. If the camera did not respond, the capture fails, or
    // the JPEG does not fit the size budget, captureBase64()
    // returns nullptr and the reading goes on WITHOUT a photo — a reading
    // without an image is valid, a lost reading is not.
    imageB64Pending = withPhoto ? camera::captureBase64(imageB64Length) : nullptr;
    if (!withPhoto) {
      Serial.println("[MONITORING] reading without photo (the daily photo goes separately).");
    } else if (imageB64Pending) {
      Serial.printf("[MONITORING] image captured: %u bytes base64 (lamp %s).\n",
                    (unsigned)imageB64Length,
                    lightOnDuringCapturePending ? "on" : "off");
    } else {
      Serial.println("[MONITORING] no image (camera unavailable, no capture, or out of size).");
    }

    // 5. Photometer measurement (only if there is calibration): ONE measurement of
    // total light, with the lamp as it is. `light_raw_artificial` goes null.
    sensors::measurePhotometer(currentLightExposure, currentLightGain,
                             currentPhotoProfile,
                             currentReading.light_raw_natural, currentReading.light_raw_artificial);
    // 6. measurePhotometer() already restores JPEG when done (measureTotalLight,
    // camera/photometer.cpp); step 1 of the NEXT cycle repeats it anyway
    // -- two layers of defense, on purpose.

    hasPendingReading = true;
  }

  // Without an image, the JSON fits easily in JSON_OUTPUT_BUFFER (1 KB) —
  // that does NOT change, it is the usual path. With an image it does not fit by
  // a long way (~30-90 KB of real base64): the body goes out from a PSRAM buffer
  // requested here, and only when needed. 8 MB of PSRAM is plenty for this,
  // but requesting it on EVERY photo-less reading would waste it for no reason.
  static char stackBody[JSON_OUTPUT_BUFFER];   // off the stack
  char*       body          = stackBody;
  size_t      bodyCapacity = sizeof(stackBody);
  uint8_t*    psramBody     = nullptr;
  const char* imageToSend   = nullptr;

  if (imageB64Pending) {
    psramBody = (uint8_t*)heap_caps_malloc(camera::JSON_BODY_MAX_BYTES, MALLOC_CAP_SPIRAM);
    if (psramBody) {
      body          = (char*)psramBody;
      bodyCapacity = camera::JSON_BODY_MAX_BYTES;
      imageToSend   = imageB64Pending;
    } else {
      // No free PSRAM for the body: the reading is sent without a photo instead
      // of sending nothing.
      Serial.println("[MONITORING] no PSRAM for the body with image; sending without photo.");
    }
  }

  // `config_version` and `sensor_status` on EVERY reading (computed once per send attempt).
  protocol::SensorStateEntry sensorStates[protocol::MAX_SENSOR_STATES];
  const protocol::ExtrasReading extras = readingExtras(currentReading, sensorStates);

  size_t n = protocol::buildReadings(body, bodyCapacity, deviceId,
                                          currentReading, imageToSend,
                                          lightOnDuringCapturePending, nullptr, &extras);
  if (n == 0 && imageToSend) {
    // Should not happen — camera::captureBase64() already clips by
    // JPEG_MAX_BYTES and JSON_BODY_MAX_BYTES leaves plenty of margin
    // (camera tests in test/test_logic/test_logic.cpp) — but if the
    // body with the image did not fit for whatever reason, it is retried WITHOUT a photo in
    // the same buffer before discarding the whole reading.
    Serial.println("[MONITORING] the body with image did not fit; sending without photo.");
    n = protocol::buildReadings(body, bodyCapacity, deviceId, currentReading,
                                     nullptr, lightOnDuringCapturePending, nullptr, &extras);
  }

  if (n == 0) {
    // An empty reading_id or a light without a valid unit are not fixed by
    // retrying with the SAME payload: this reading is discarded.
    Serial.println("[MONITORING] the reading could not be built; discarding it.");
    if (psramBody) heap_caps_free(psramBody);
    hasPendingReading = false;
    imageB64Pending = nullptr;
    if (testOnPending) {
      // See the variable's comment, above: this is the power-on
      // test, not a routine reading -- it does not wait for
      // monitoringIntervalMin (30 min by default). hasPendingReading is already
      // false, so the next attempt builds a NEW reading
      // (fresh sensors and photo), instead of retrying what just
      // failed.
      Serial.println("[MONITORING] this was the power-on test: retrying soon, not at "
                      "the normal interval.");
      applyBackoff();
      return;
    }
    resetHttpBackoff();
    scheduleNextReading();
    return;
  }

  // Deliberate diagnostics, only when there is a photo: it is the only moment
  // /readings sends a large body over HTTPS -- if MQTT over TLS
  // (mqtt_client.cpp) is already connected, this POST opens
  // a SECOND TLS context while the first (MQTT) is still alive. Each active
  // mbedtls context costs ~32 KB of INTERNAL RAM (never PSRAM,
  // CONFIG_MBEDTLS_INTERNAL_MEM_ALLOC=1 in the framework's sdkconfig).
  // This has not been verified on the real board; these two lines leave
  // the evidence on the serial port itself the day it is flashed and tested
  // with MQTT and a photo really coinciding.
  const bool heapDiagnostic = (imageToSend != nullptr);
  if (heapDiagnostic) {
    Serial.printf("[MONITORING] free heap before /readings WITH PHOTO: %u bytes (MQTT %s).\n",
                  (unsigned)ESP.getFreeHeap(),
                  network::mqtt::connected() ? "connected" : "disconnected");
  }

  // Short blue flash: fired HERE, right before the synchronous
  // call, not after the result -- "sending a reading" is what is
  // happening during postReadings(), retryable or not, and
  // sendFlash() already turns itself off after its 150 ms without needing
  // to know when that happens.
  ui::sendFlash();

  net::Response& resp = httpResponse();
  net::postReadings(body, deviceToken, resp);

  if (heapDiagnostic) {
    Serial.printf("[MONITORING] free heap after /readings WITH PHOTO: %u bytes.\n",
                  (unsigned)ESP.getFreeHeap());
    // The `Response` is no longer on the stack, but HTTPClient's TLS is: the minimum margin
    // left on loop()'s stack (12 KB) so far, for the bench.
    Serial.printf("[MONITORING] loop() stack: minimum free %u bytes.\n",
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  }

  // The body has already gone out (postReadings is synchronous): free on all
  // paths from here on, success, retry or discard.
  if (psramBody) heap_caps_free(psramBody);

  if (isRetryable(resp)) {
    // retryable (429/5xx/network failure): the SAME reading stays
    // pending — same reading_id and same image — and is retried with
    // backoff. This was ALREADY fast (HTTP_BACKOFF_MS, cap 60 s) even before
    // testOnPending: a network or server failure never
    // waited for monitoringIntervalMin, neither for the first reading nor for the
    // routine ones -- so this block does not need to look at the flag.
    Serial.printf("[MONITORING] %s: retrying the same reading with backoff.\n",
                  resp.failure_network ? "network failure" : "retryable error");
    applyBackoff(resp);
    return;
  }

  // From here on: 2xx, or a DEFINITIVE rejection (400/401/403/404/409/413/
  // 422) -- in both cases this particular reading is not repeated
  // as is.
  hasPendingReading = false;
  imageB64Pending = nullptr;

  if (resp.status >= 200 && resp.status < 300) {
    // Exactly 8 keys since contract v2: next_interval_min no longer
    // travels alone, so parseInterval() is no use here (that function
    // remains the one for /capabilities, which is NOT extended).
    protocol::ReadingsResponse rr;
    if (protocol::parseReadingsResponse(resp.body, resp.length, rr) == protocol::Result::OK) {
      applyInterval(rr.next_interval_min);
      adoptDeadlines(rr.next_read_at, rr.next_photo_at);   // replaces the previous ones
      applyServerSettings(rr.light_exposure_present, rr.light_exposure, rr.light_gain,
                            rr.light_brightness, rr.camera_profile, rr.firmware_update);
    }
    Serial.println("[MONITORING] reading delivered.");
    resetHttpBackoff();
    if (testOnPending) {
      // The power-on test REALLY passed -- not just that the
      // backend accepted the pairing (handshake()) or the
      // inventory (selfTest()), but that the full reading -- the
      // sensors that responded AND their photo -- is already in the database.
      // Now it really is "operational" (the LED says that
      // the test went well).
      testOnPending = false;
      Serial.println("[MONITORING] power-on test passed: first reading delivered.");
      ui::setState(ui::LedState::OPERATIONAL);   // solid blue
    }
    scheduleNextReading();
    return;
  }

  // Definitive rejection.
  Serial.printf("[MONITORING] %d code=%s: reading discarded.\n", resp.status, resp.code);

  if (testOnPending) {
    // Same reasoning as the n==0 block, above: this is NOT the
    // routine reading that the protocol says to discard until the next
    // interval -- it is the power-on test, and someone who has just paired
    // their first plant is staring at the screen right now. A new
    // reading is armed soon (hasPendingReading is already false, above)
    // instead of assuming the rejection is permanent: the self-test just
    // accepted a coherent payload seconds ago, so the most likely
    // cause of a rejection here is a transient backend condition (e.g. the
    // plant registration still settling), not an error that will
    // repeat forever.
    Serial.println("[MONITORING] this was the power-on test: retrying soon, not at "
                    "the normal interval.");
    applyBackoff(resp);
    return;
  }

  // Routine reading: a one-off 422 does not kill the node — it is discarded and
  // the NEXT reading goes out at the next normal interval, without accumulating
  // backoff.
  resetHttpBackoff();
  scheduleNextReading();
}

// ---------------------------------------------------------------------------
// Serves the "Read now" request raised by processReadOrderMqtt().
// Called from loop() BEFORE dueNow() and does not touch nextAction, the
// HTTP backoff or the pending periodic reading (currentReading): the
// normal monitoring interval is neither advanced nor delayed, and a periodic
// reading that is being retried carries on. A reading WITHOUT photo but WITH photometer (same
// path as the periodic one), with the usual readAll()/buildReadings()
// plus the request_id. A single POST attempt: the request expires after 60 s
// on the server, and retrying late would only produce a "normal" reading with
// AI. The response settings (next_interval_min, etc.) are ignored: the next periodic
// reading picks them up.
// ---------------------------------------------------------------------------
static constexpr uint32_t READ_NOW_EXPIRY_MS = 45000;   // margin under the server's 60 s

static void handleReadNow() {
  if (!readNowPending) return;
  if (state != State::MONITORING) return;   // served on reaching MONITORING (or expires)
  readNowPending = false;
  if ((uint32_t)(millis() - readNowReceivedMs) > READ_NOW_EXPIRY_MS) {
    Serial.println("[READ_NOW] the request expired before it could be served; discarding it.");
    return;
  }
  strcpy(readNowLastHandled, readNowId);

  protocol::Reading reading;
  protocol::initialize(reading);
  reading = sensors::readAll(network::ntp::epoch());
  char uuid[protocol::MAX_READING_ID];
  generateUuidV4(uuid);
  protocol::setReadingId(reading, uuid);
  Serial.printf("[READ_NOW] request_id=%s\n", readNowId);

  // Light by the SAME path as the periodic one (measurePhotometer: without calibration
  // -> raw values null). No photo: nothing is captured and no frames
  // are discarded. It measures TOTAL light without touching the lamp, whether it is
  // on or not. measurePhotometer()
  // leaves the camera in JPEG with the current profile.
  const uint32_t lightStart = millis();
  sensors::measurePhotometer(currentLightExposure, currentLightGain,
                           currentPhotoProfile,
                           reading.light_raw_natural, reading.light_raw_artificial);
  Serial.printf("[READ_NOW] photometer: %lu ms.\n", (unsigned long)(millis() - lightStart));
  printReading(reading);

  static char body[JSON_OUTPUT_BUFFER];   // off the stack (not reentrant: see httpResponse)
  protocol::SensorStateEntry sensorStates[protocol::MAX_SENSOR_STATES];
  const protocol::ExtrasReading extras = readingExtras(reading, sensorStates);
  const size_t n = protocol::buildReadings(body, sizeof(body), deviceId, reading,
                                                nullptr, false, readNowId, &extras);
  if (n == 0) {
    Serial.println("[READ_NOW] the reading could not be built; discarding it.");
    return;
  }
  ui::sendFlash();
  net::Response& resp = httpResponse();
  net::postReadings(body, deviceToken, resp);
  Serial.printf("[READ_NOW] sent: status=%d.\n", resp.status);
}

// ---------------------------------------------------------------------------
void setup() {
  // FIRST OF ALL: the pump (IO12) and the fan (IO2) to
  // LOW, even before the OTA limit. Each is driven through a transistor with the
  // base on that pin: HIGH = a 12 V motor spinning. Until this line nobody controls
  // them; pinMode() switches them to plain GPIO function.
  // No Serial on purpose: the UART is not initialized yet.
  arms::pump::arm().forceLow();
  arms::fan::arm().forceLow();

  // SECOND line of setup(), before ANYTHING else -- not even Serial.begin(): if the running image
  // is PENDING_VERIFY, it arms the absolute 15 min limit (its own esp_timer,
  // independent of loop() ever running again).
  // Without this, a hang inside setup() itself (camera, WiFi,
  // NVS...) of a bad image would have NO way back.
  armHardConfirmationLimit();

  Serial.begin(115200);
  delay(2000);

  computeDeviceId();

  if (imagePendingConfirmation) {
    Serial.println("[OTA] unconfirmed image (PENDING_VERIFY): confirmation deadlines start "
                    "(180 s renewable / 15 min absolute limit).");
  }

  Serial.println();
  Serial.println("== AI GARDENER · NODE ======================================");
  Serial.printf("firmware   : %s\n", FW_VERSION);
  Serial.printf("board      : %s\n", BOARD_NAME);
  Serial.printf("device_id  : %s\n", deviceId);
  Serial.printf("PSRAM      : %.1f MB\n", ESP.getPsramSize() / 1048576.0);
  // Baseline of free internal RAM, BEFORE opening any TLS context
  // (neither HTTPS to the backend nor MQTT over 8883) NOR the configuration
  // portal (net/portal.cpp), which only runs below if needed
  // and always BEFORE those two. It lets you compare against the warnings in
  // measure() below: if the node reaches /readings with a photo with MQTT already
  // connected (two TLS contexts at once, ~32 KB of internal RAM each
  // per CONFIG_MBEDTLS_SSL_MAX_CONTENT_LEN in the sdkconfig), this line is the
  // starting point to know how much is left.
  Serial.printf("free heap  : %u bytes (boot, no TLS or portal open yet)\n",
                (unsigned)ESP.getFreeHeap());
  Serial.println();

  // The LED and the button are initialized BEFORE resolveCredentials() on
  // purpose: if there is no stored WiFi that call does not return (it opens the
  // portal, see below), and the portal itself needs the LED ready
  // to draw its green blink (net/portal.cpp, "NO_WIFI"). The
  // portal does not need the button, but it does no harm to have it armed already.
  ui::begin();
  ui::button::begin();

  // resolveCredentials() may NEVER return: without a stored WiFi (first
  // boot, or after a factory reset via the held button, see
  // ui/button.h) it brings up the configuration portal and reboots the node as soon as
  // the user saves something -- see net/portal.h. It is called BEFORE
  // touching camera/sensors/MQTT/HTTP on purpose: that way the portal never
  // coincides in memory with the two TLS contexts mentioned above.
  resolveCredentials();

  // Server settings remembered across boots: on the fleet path (useNvs), whatever was already in
  // NVS from a previous calibration/profile; in the development shortcut, the
  // factory default -- resolveCredentials() does not open NVS on that path
  // (see that function's big comment), so there is nothing to read.
  if (useNvs) {
    const store::Credentials c = store::load();
    currentLightExposure = c.light_exposure;
    currentLightGain   = c.light_gain;
    currentPhotoProfile     = c.camera_profile;
    currentServerBrightness = c.light_brightness;
    // The interval the node already knew before powering off. NVS is just another input: only
    // what passes the same validation as the server response is accepted (1..2880).
    if (protocol::cadence::intervalValid(c.interval_min)) {
      monitoringIntervalMin = c.interval_min;
      Serial.printf("[INTERVAL] recovered from NVS: %u min.\n", (unsigned)monitoringIntervalMin);
    }
  } else {
    protocol::setDefaultPhotoProfile(currentPhotoProfile);
    currentServerBrightness = LIGHT_BRIGHTNESS_DEFAULT;
  }

  // A device_token that was ALREADY in NVS before this boot (fleet path,
  // useNvs) means a node that was paired at some point, not a new one --
  // even though handshake() has not confirmed it again DURING THIS
  // boot. Without this, a node that loses power right during a
  // long router outage (both at once: an area blackout, for
  // example) would reboot with nodeAlreadyPaired false and could end up
  // evicted to the portal by loop()/networkNotFound() before even
  // attempting the first handshake -- precisely the node that least deserves it,
  // because it was already paired. See the variable's comment
  // (above) for the rest of the reasoning.
  if (useNvs) nodeAlreadyPaired = deviceToken[0] != '\0';

  // From here on there is a stored WiFi (or the development shortcut): time to
  // connect and set the clock before talking to the backend.
  // The LED stays in CONNECTING until handshake() knows whether the node
  // is paired or not (see the HelloBranch branches below).
  ui::setState(ui::LedState::CONNECTING);

  sensors::begin();
  network::begin(wifiSsidRuntime, wifiPassRuntime);
  // does not connect yet; see mqtt_client.h. MQTT_HOST is a factory value (config.h);
  // mqttUserRuntime/mqttPassRuntime may be empty (see above), in
  // which case mqtt_client.cpp simply does not try to connect. Seven
  // callbacks: orders, photometer, photo, ota, read-now, IR learning and control.
  network::mqtt::begin(deviceId, processOrderMqtt, processPhotometerOrderMqtt,
                     processPhotoOrderMqtt, processOtaOrderMqtt,
                     processReadOrderMqtt, processIrOrderMqtt, processCtlOrderMqtt,
                     MQTT_HOST, mqttUserRuntime, mqttPassRuntime);
  network::mqtt::setOwnCredential(deviceToken);   // user = device_id, password = device_token
  // The configuration the server sent via `ctl_cmd config` and the node saved in NVS (per-arm ceilings,
  // probe calibration, lamp parameters). It is REVALIDATED on load: a corrupt or different-format blob
  // goes back to factory with version 0, and the server resends it with the first reading. Without NVS (development shortcut)
  // the factory one applies until one arrives.
  {
    protocol::NodeConfig cfg = protocol::factoryConfig();
    if (useNvs && !store::loadNodeConfig(cfg))
      Serial.println("[config] no valid configuration in NVS: using factory (version 0).");
    applyNodeConfig(cfg);
    Serial.printf("[config] version %ld; light/pump/fan ceilings %lu/%lu/%lu s (0 = compiled).\n",
                  (long)cfg.version, (unsigned long)cfg.max_light_s, (unsigned long)cfg.max_pump_s,
                  (unsigned long)cfg.max_fan_s);
  }

  // IR emitter and the lamp timer inherited from before the reboot (NVS);
  // the receiver stays off until an ir_cmd arrives.
  arms::light::begin();
  arms::light::setVerifier({ verifyOpen, verifyMeasure, verifyClose });
  arms::ir::begin();
  // The hardware timers of the pump and fan; the pins
  // have been LOW since the first line.
  arms::pump::arm().begin();
  arms::fan::arm().begin();


  // Initialized before WiFi: if it fails, we want to see it as early as
  // possible over serial, and the real result (did it respond or not) is what
  // selfTest() declares in /capabilities — "installed and ok" is not asserted without
  // having checked it.
  const bool cameraOk = camera::begin();
  Serial.printf("camera     : %s (%s)\n", cameraOk ? "OK" : "no response", CAMERA_MODEL);

  Serial.printf("Connecting to \"%s\"...\n", wifiSsidRuntime);
  state = State::HANDSHAKE;
  scheduleInMs(0);   // the handshake only waits for WiFi, not for a timer
}

void loop() {
  // The LED and the button are refreshed on the FIRST line of loop(), before
  // anything else, on purpose: further down there are several branches that
  // return early (no WiFi, no NTP, STOPPED...) and if the refresh
  // came after those branches, the LED would stop blinking and the button
  // would stop counting the held time whenever the node stays on
  // any of those paths -- exactly the moments when seeing the node's state
  // and having the button's escape route matter most.
  ui::update();
  ui::button::update();

  // CRITICAL FIX (the most serious of the safety issues). It goes here, on the REAL FIRST line of loop()
  // (right after the two above) and NEVER behind any `return`
  // conditioned on network::connected()/networkNotFound()/state: the device_token
  // survives an OTA (it only writes app0/app1, never NVS), so a node
  // ALREADY paired has nodeAlreadyPaired==true again in the new image, and
  // the only automatic path back to the portal is blocked by
  // design for that node. If this check lived behind the
  // `if (!network::connected())` below, a WiFi that fails to connect in the
  // new image (the test scenario) would leave the confirmation
  // deadline NEVER evaluated -- a de facto brick.
  checkConfirmationDeadline();

#if defined(OTA_TEST_RESTART)
  // Test binary for the USB script that reboots itself 20 s after
  // boot -- the bootloader aborts it on the second boot for still being
  // PENDING_VERIFY and unconfirmed.
  {
    static bool alreadyRestarted_ = false;
    if (!alreadyRestarted_ && millis() >= 20000) {
      alreadyRestarted_ = true;
      Serial.println("[OTA_TEST_RESTART] 20 s elapsed: rebooting on purpose.");
      delay(50);
      ESP.restart();
    }
  }
#endif

  // The button replaces the old double-reboot as the only way back to the
  // portal: holding it for 10 s is an intent that an
  // accidental power cut cannot fabricate on its own, unlike "the node rebooted
  // twice in a row". It is checked up here, BEFORE the STOPPED branch below, so that it also
  // serves as an escape if the node was halted by a BRAND_INVALID. It only
  // has effect with useNvs: in the development shortcut store::begin() was not called
  // (resolveCredentials() does not go down that path), so
  // there is no open NVS to erase and no portal to return to.
  if (useNvs && ui::button::heldCompleted()) {
    Serial.println("[BUTTON] held 10 s: erasing the stored WiFi and returning to the portal.");
    store::clearWifi();
    delay(100);   // gives the Serial.println() above time to flush before restarting
    ESP.restart();
  }

  network::update();

  // Go back to the portal when the stored network DOES NOT EXIST, not just
  // when it has not connected yet -- see net/wifi_mgr.h: networkNotFound()
  // only becomes true after several CONSECUTIVE retries with
  // WL_NO_SSID_AVAIL. This is the real case behind this block: a node in
  // the field kept retrying NO_AP_FOUND forever, and from
  // the outside the LED (CONNECTING blinked just like
  // "something is happening right now") gave no way to tell it apart from a
  // simple delay. The choice is to GO BACK TO THE PORTAL, not a new LED color,
  // because a new color would require the person in front of the node -- with no
  // cable, no console, no more information than the LED itself -- to know
  // beforehand what that color means. Seeing the portal screen again, by
  // contrast, needs no legend: it is the SAME screen that
  // was used to configure the node the first time, so seeing it again
  // IS the instruction ("pick your network again"). The stored
  // WiFi is not erased before entering (unlike the held button, above):
  // the portal form does not prefill it anyway, and
  // saveWifi() in portal.cpp overwrites it as soon as the user submits
  // the form. It only applies with useNvs: in the development
  // shortcut (secrets.h) there is no portal to return to, and a misspelled
  // network typed by hand there is the programmer's error, not the kit user's.
  //
  // And it only applies with !nodeAlreadyPaired (see that variable's comment,
  // above): the same repeated WL_NO_SSID_AVAIL that betrays a network that
  // never existed is indistinguishable, from the outside, from a router that is
  // rebooting -- and a node that is ALREADY paired and working must not
  // lose its configuration (and go out of service until someone goes
  // in person) just because the router took longer than expected to come back.
  // That node keeps retrying without limit with wifi_mgr's normal backoff
  // (cap 30 s per attempt) until the router returns.
  if (useNvs && !nodeAlreadyPaired && network::networkNotFound()) {
    Serial.println("[WIFI] the stored network does not appear after several attempts. Returning to the portal.");
    store::savePortalReason(store::NETWORK_NOT_FOUND_REASON);
    // A live MQTT/TLS session may exist here (network::mqtt::update() has
    // been running since there is WiFi, on every pass of loop() further
    // down in this same loop) -- it is closed BEFORE the portal
    // switches the WiFi mode to AP_STA and sets up its own AP/WebServer/DNSServer
    // (see net/mqtt_client.h): leaving it open would violate from here on
    // the invariant "the portal runs before any TLS context exists"
    // that holds for entering the portal from setup() -- this is a second,
    // later entry point where that invariant no longer holds by itself.
    network::mqtt::disconnect();
    network::portal::run(deviceId);   // does not return
    return;   // unreachable in practice; kept for readability
  }

  // Same mechanism, same criterion (useNvs && !nodeAlreadyPaired) as the
  // block above, but for network::wrongPassword() (wifi_mgr.h):
  // several CONSECUTIVE WIFI_REASON_AUTH_FAIL disconnect reasons with the
  // stored password -- counted in real time by wifi_mgr.cpp
  // (onDisconnect()), not sampled here. This is no longer a lukewarm
  // "best effort" distinction: AUTH_FAIL is an explicit verdict from the driver itself
  // (see the comment of wrongPassword() in wifi_mgr.h), so
  // both the log here and the reason stored for the portal are
  // worded as a statement.
  if (useNvs && !nodeAlreadyPaired && network::wrongPassword()) {
    Serial.println("[WIFI] the router rejected the stored password (WIFI_REASON_AUTH_FAIL "
                    "repeated). Returning to the portal.");
    store::savePortalReason(store::WRONG_PASSWORD_REASON);

    // The LED stays blinking red for a few seconds (LedState::
    // WIFI_REJECTED) BEFORE jumping to the portal -- if
    // network::portal::run() were called right away, that function paints NO_WIFI (green)
    // as soon as it starts (portal.cpp) and the red warning would have lasted a single
    // pass of loop(), invisible in practice (it has to be seen DURING
    // those seconds). ui::update()/ui::button::update() keep being called
    // inside this wait -- the same as portal::run()'s own for(;;) --
    // so the blink is really visible and the held button does not stop counting if
    // someone has it pressed right now.
    ui::setState(ui::LedState::WIFI_REJECTED);
    const uint32_t warningEnd = millis() + WRONG_PASSWORD_WARNING_MS;
    while ((int32_t)(millis() - warningEnd) < 0) {
      ui::update();
      ui::button::update();
      // Check the button IN HERE, not just keep its timer alive:
      // heldCompleted() reports ONCE per press, so if the
      // ten seconds complete right during these few, the report would be lost
      // forever and the user would have a finger on it with nothing happening.
      // The effect is the same as above in loop(): forget the WiFi and reboot.
      if (useNvs && ui::button::heldCompleted()) {
        Serial.println("[BUTTON] held 10 s during the warning: erasing the stored WiFi.");
        store::clearWifi();
        delay(100);
        ESP.restart();
      }
      delay(2);
    }

    network::mqtt::disconnect();
    network::portal::run(deviceId);   // does not return
    return;   // unreachable in practice; kept for readability
  }

  // With a new image still on trial, do NOT connect to MQTT. Confirmation
  // depends ONLY on the HTTP /hello, and a TLS connection to the broker in the same
  // pass (with no maximum time of its own: WiFiClientSecure leaves the handshake at
  // 120 s) would only delay that /hello and lengthen the window in which a power
  // cut discards a good firmware. On confirmation, the next pass
  // connects as usual; orders that arrived in the meantime are picked up by the
  // backup channel (/hello and /readings).
  if (!imagePendingConfirmation) {
    network::mqtt::update();   // subscribes to cmd / publishes ack; never blocks (mqtt_client.h)
  }

  // The lamp is ALWAYS updated, outside dueNow() and BEFORE the
  // WiFi/NTP gates: the timer of an `on` is fulfilled by the NODE (it emits
  // `off` over infrared) even without WiFi or broker, and after a reboot it
  // resolves the stored deadline as soon as there is time (or switches off when the cap runs out).
  // Listening for a button to be learned also goes here: it counts with millis()
  // and does not block. What is reported to the server (arm_state, boot, the learned
  // button) is published/uploaded further down, when there is network.
  arms::light::update();
  // The pump and fan have already turned themselves off via their hardware timer even if loop()
  // was blocked for seconds; here only the end is collected and the deferred ACK sent.
  arms::pump::arm().update();
  arms::fan::arm().update();
  publishPulseEnds();
  handleIrLearning();
  publishNodeEvents();
  // If `boot` is still pending it goes FIRST: the heartbeat waits for the pass after it has gone out.
  if (!bootPending) publishHeartbeat();

  if (state == State::STOPPED) {
    delay(1000);   // BRAND_INVALID: truly terminal, no retry.
    return;
  }

  if (!network::connected()) {
    delay(50);      // wifi_mgr is already retrying with its own backoff
    return;
  }

  // NTP starts as soon as there is WiFi for the first time, not before:
  // configTime() needs to resolve the pool hostname and that requires network. From then on
  // HANDSHAKE/SELF_TEST/MONITORING wait for the clock to be correct
  // before attempting anything -- all three speak HTTPS (net/http_client.cpp) and
  // without time the certificate validation cannot complete (net/ntp.h).
  static bool ntpStarted = false;
  if (!ntpStarted) {
    network::ntp::begin();
    ntpStarted = true;
  }
  if (!network::ntp::synced()) {
    network::ntp::update();
    delay(50);
    return;
  }

  uploadIrResult();
  handleReadNow();
  handleControl();

  if (!dueNow()) { delay(20); return; }

  switch (state) {
    case State::HANDSHAKE:   handshake(); break;
    case State::SELF_TEST:   selfTest();  break;
    case State::MONITORING:  measure();     break;
    case State::STOPPED:    break;   // unreachable, handled above
  }
}
