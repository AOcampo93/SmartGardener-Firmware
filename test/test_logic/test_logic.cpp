// ===========================================================================
// Sensor and arm logic tests -- no board needed:
//     pio test -e native
//
// Covers, besides the protocol: soil moisture normalization, the arm
// registry and dispatch, and the canopy state machine with injected time --
// including the millis() overflow at 49 days, which would otherwise require
// keeping the node powered on for seven weeks to reproduce.
// ===========================================================================
#include <unity.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "arms/canopy_fsm.h"
#include "arms/limits.h"
#include "arms/remote_logic.h"
#include "arms/pulse_logic.h"
#include "arms/registry.h"
#include "camera/camera_limits.h"
#include "config/config.h"
#include "net/mqtt_credentials.h"
#include "net/ota_version.h"
#include "sensors/calibration.h"
#include "sensors/light_calc.h"

using namespace sensors;
using namespace arms;

// ---------------------------------------------------------------------------
// Soil moisture: the scale is inverted
// ---------------------------------------------------------------------------
// --- DHT11: an all-zero frame passes the checksum --------------------------
// The exact case that reached production: the node sent 0.7 C with 0 %RH
// while the same sensor gave 25.2 C and 57 %RH in the diagnostic.
void test_dht_all_zero_frame_is_discarded(void) {
  TEST_ASSERT_FALSE(sensors::plausibleFrame(0.0f, 0.0f));
}

void test_dht_the_real_production_case_is_discarded(void) {
  TEST_ASSERT_FALSE(sensors::plausibleFrame(0.7f, 0.0f));
  TEST_ASSERT_FALSE(sensors::plausibleFrame(0.9f, 0.0f));
}

void test_dht_a_genuine_measurement_is_accepted(void) {
  // The one the diagnostic gave with a healthy sensor, 30 out of 30 times.
  TEST_ASSERT_TRUE(sensors::plausibleFrame(25.2f, 57.0f));
  TEST_ASSERT_TRUE(sensors::plausibleFrame(26.3f, 57.0f));
}

void test_dht_the_declared_range_edges_are_accepted(void) {
  // The DHT11 datasheet declares 20-90 %RH and 0-50 C: the extremes are valid.
  TEST_ASSERT_TRUE(sensors::plausibleFrame(0.0f, 20.0f));
  TEST_ASSERT_TRUE(sensors::plausibleFrame(50.0f, 90.0f));
}

void test_dht_outside_the_sensor_range_is_discarded(void) {
  // A humidity of 19 is not just odd: this sensor cannot measure it.
  TEST_ASSERT_FALSE(sensors::plausibleFrame(25.0f, 19.0f));
  TEST_ASSERT_FALSE(sensors::plausibleFrame(25.0f, 91.0f));
  TEST_ASSERT_FALSE(sensors::plausibleFrame(-1.0f, 57.0f));
  TEST_ASSERT_FALSE(sensors::plausibleFrame(51.0f, 57.0f));
}

void test_soil_dry_is_zero(void) {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, normalizeHumidity(3200, 3200, 1400));
}

void test_soil_wet_is_100(void) {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, normalizeHumidity(1400, 3200, 1400));
}

void test_soil_midpoint(void) {
  // 2300 is exactly halfway between 3200 and 1400.
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 50.0f, normalizeHumidity(2300, 3200, 1400));
}

void test_soil_drier_than_air_is_clamped(void) {
  // A raw value above the one calibrated as "dry" is still 0 %, not negative.
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, normalizeHumidity(4095, 3200, 1400));
}

void test_soil_wetter_than_water_is_clamped(void) {
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, normalizeHumidity(0, 3200, 1400));
}

void test_soil_inverted_calibration_gives_nan(void) {
  // If someone enters dry < wet, the calibration is wrong. Returning a
  // plausible but false number would be worse: the backend would water blindly.
  TEST_ASSERT_TRUE(isnan(normalizeHumidity(2000, 1400, 3200)));
}

void test_soil_degenerate_calibration_gives_nan(void) {
  TEST_ASSERT_TRUE(isnan(normalizeHumidity(2000, 2000, 2000)));
}

// ---------------------------------------------------------------------------
// Relative light
// ---------------------------------------------------------------------------
void test_light_relative(void) {
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f,   normalizeRelativeLight(0, 4095));
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, normalizeRelativeLight(4095, 4095));
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 50.0f,  normalizeRelativeLight(2048, 4095));
}

void test_light_invalid_params(void) {
  TEST_ASSERT_TRUE(isnan(normalizeRelativeLight(100, 0)));
  TEST_ASSERT_TRUE(isnan(normalizeRelativeLight(-1, 4095)));
}

// ---------------------------------------------------------------------------
// Arm registry
// ---------------------------------------------------------------------------
void test_registry_empty(void) {
  Registry r;
  r.clear();
  TEST_ASSERT_EQUAL(0, r.size());
  TEST_ASSERT_NULL(r.find("valve"));
  TEST_ASSERT_FALSE(r.isInstalled("valve"));
}

void test_registry_add_and_lookup(void) {
  Registry r;
  r.clear();
  TEST_ASSERT_TRUE(r.add("valve", "PCF8574:CH0", true, true));
  TEST_ASSERT_EQUAL(1, r.size());

  const Arm* b = r.find("valve");
  TEST_ASSERT_NOT_NULL(b);
  TEST_ASSERT_EQUAL_STRING("PCF8574:CH0", b->channel);
  TEST_ASSERT_TRUE(r.isInstalled("valve"));
}

void test_registry_missing_arm_is_not_installed(void) {
  // The case that makes the product useful: the AI asks to water, there is no
  // valve, the ACK says not_installed and the backend escalates to the user by push.
  Registry r;
  r.clear();
  r.add("fan", "PCF8574:CH1", true, true);
  TEST_ASSERT_FALSE(r.isInstalled("valve"));
  TEST_ASSERT_TRUE(r.isInstalled("fan"));
}

void test_registry_declared_but_not_installed(void) {
  Registry r;
  r.clear();
  r.add("heater", "PCF8574:CH2", false, false);
  TEST_ASSERT_NOT_NULL(r.find("heater"));   // the backend knows it exists...
  TEST_ASSERT_FALSE(r.isInstalled("heater"));  // ...but that it is not fitted
}

void test_registry_updates_instead_of_duplicating(void) {
  // The self-test runs on EVERY boot. Without this, the registry would fill up
  // with copies of the same arm and exhaust its 8 slots by the fourth reboot.
  Registry r;
  r.clear();
  r.add("valve", "595:CH0", true, true);
  r.add("valve", "PCF8574:CH0", true, false);   // migrated to another expander
  TEST_ASSERT_EQUAL(1, r.size());
  TEST_ASSERT_EQUAL_STRING("PCF8574:CH0", r.find("valve")->channel);
  TEST_ASSERT_FALSE(r.find("valve")->ok);
}

void test_registry_full(void) {
  Registry r;
  r.clear();
  char type[8];
  for (size_t i = 0; i < MAX_ARMS; i++) {
    snprintf(type, sizeof(type), "b%zu", i);
    TEST_ASSERT_TRUE(r.add(type, "GPIO:1", true, true));
  }
  TEST_ASSERT_EQUAL(MAX_ARMS, r.size());
  TEST_ASSERT_FALSE(r.add("one_more", "GPIO:2", true, true));
  TEST_ASSERT_EQUAL(MAX_ARMS, r.size());   // it was not corrupted
}

void test_registry_name_too_long(void) {
  Registry r;
  r.clear();
  TEST_ASSERT_FALSE(r.add(
      "an_arm_type_with_an_extremely_long_name", "GPIO:1", true, true));
  TEST_ASSERT_EQUAL(0, r.size());
}

void test_registry_nulls(void) {
  Registry r;
  r.clear();
  TEST_ASSERT_FALSE(r.add(nullptr, "GPIO:1", true, true));
  TEST_ASSERT_FALSE(r.add("valve", nullptr, true, true));
  TEST_ASSERT_NULL(r.find(nullptr));
}

void test_result_names_arm(void) {
  // These strings travel literally in the ACK's `result` field.
  TEST_ASSERT_EQUAL_STRING("ok", name(Result::OK));
  TEST_ASSERT_EQUAL_STRING("timeout", name(Result::TIMEOUT));
  TEST_ASSERT_EQUAL_STRING("not_installed", name(Result::NOT_INSTALLED));
}

// ---------------------------------------------------------------------------
// Canopy state machine
// ---------------------------------------------------------------------------
void test_canopy_starts_moving(void) {
  CanopyFSM d;
  d.start(Direction::UP, 1000, 20000);
  TEST_ASSERT_EQUAL(CanopyState::MOVING, d.state());
  TEST_ASSERT_TRUE(d.motorShouldRun());
  TEST_ASSERT_EQUAL(Direction::UP, d.direction());
}

void test_canopy_stops_at_the_limit_switch(void) {
  CanopyFSM d;
  d.start(Direction::DOWN, 1000, 20000);
  TEST_ASSERT_EQUAL(CanopyState::MOVING, d.update(3000, false));
  TEST_ASSERT_EQUAL(CanopyState::ARRIVED,    d.update(5000, true));
  TEST_ASSERT_FALSE(d.motorShouldRun());
}

void test_canopy_timeout_cuts_the_motor(void) {
  // The safety test: if the switch is never reached, the motor is cut anyway.
  CanopyFSM d;
  d.start(Direction::UP, 1000, 20000);
  TEST_ASSERT_EQUAL(CanopyState::MOVING, d.update(20999, false));
  TEST_ASSERT_EQUAL(CanopyState::TIMEOUT,  d.update(21000, false));
  TEST_ASSERT_FALSE(d.motorShouldRun());
}

void test_canopy_final_beats_timeout(void) {
  // If it arrives exactly at the limit, it arrived. No failure that did not happen is reported.
  CanopyFSM d;
  d.start(Direction::UP, 1000, 20000);
  TEST_ASSERT_EQUAL(CanopyState::ARRIVED, d.update(21000, true));
}

void test_canopy_final_state_is_stable(void) {
  // Once stopped, continuing to call update() must not revive the motor.
  CanopyFSM d;
  d.start(Direction::UP, 1000, 20000);
  d.update(2000, true);
  TEST_ASSERT_EQUAL(CanopyState::ARRIVED, d.update(99999, false));
  TEST_ASSERT_FALSE(d.motorShouldRun());
}

void test_canopy_millis_overflow(void) {
  // millis() goes back to zero after 49.7 days. A node left outdoors gets there.
  // With a naive comparison (now > start + timeout) the motor would keep
  // spinning forever at exactly that moment.
  const uint32_t almost_max = 0xFFFFFF00u;   // ~4 s before overflow
  CanopyFSM d;
  d.start(Direction::UP, almost_max, 20000);

  // 1 s later: it has already overflowed (0xFFFFFF00 + 1000 wraps around), but
  // only 1 s has really passed -> it must keep moving.
  const uint32_t after_overflow = almost_max + 1000u;
  TEST_ASSERT_EQUAL(CanopyState::MOVING, d.update(after_overflow, false));
  TEST_ASSERT_EQUAL_UINT32(1000u, d.elapsed(after_overflow));

  // And at 20 real seconds, the timeout fires just as if there had been no overflow.
  TEST_ASSERT_EQUAL(CanopyState::TIMEOUT, d.update(almost_max + 20000u, false));
}

void test_canopy_elapsed_with_overflow(void) {
  CanopyFSM d;
  d.start(Direction::DOWN, 0xFFFFFFF0u, 20000);
  TEST_ASSERT_EQUAL_UINT32(0u,   d.elapsed(0xFFFFFFF0u));
  TEST_ASSERT_EQUAL_UINT32(16u,  d.elapsed(0x00000000u));  // right at the wraparound
  TEST_ASSERT_EQUAL_UINT32(116u, d.elapsed(0x00000064u));
}

void test_canopy_manual_stop(void) {
  CanopyFSM d;
  d.start(Direction::UP, 1000, 20000);
  d.stop();
  TEST_ASSERT_EQUAL(CanopyState::STOPPED, d.state());
  TEST_ASSERT_FALSE(d.motorShouldRun());
}

void test_canopy_without_starting_moves_nothing(void) {
  CanopyFSM d;
  TEST_ASSERT_EQUAL(CanopyState::STOPPED, d.state());
  TEST_ASSERT_FALSE(d.motorShouldRun());
  TEST_ASSERT_EQUAL(CanopyState::STOPPED, d.update(50000, false));
}

// ---------------------------------------------------------------------------
// Camera image limits
// ---------------------------------------------------------------------------
void test_camera_real_jpeg_fits(void) {
  // The frames measured in the camera diagnostic: 21, 27 and 27 kB.
  TEST_ASSERT_TRUE(camera::jpegFits(21 * 1024));
  TEST_ASSERT_TRUE(camera::jpegFits(27 * 1024));
}

void test_camera_jpeg_at_the_limit_fits(void) {
  TEST_ASSERT_TRUE(camera::jpegFits(camera::JPEG_MAX_BYTES));
}

void test_camera_jpeg_above_the_limit_does_not_fit(void) {
  TEST_ASSERT_FALSE(camera::jpegFits(camera::JPEG_MAX_BYTES + 1));
}

void test_camera_empty_jpeg_does_not_fit(void) {
  // 0 bytes is not a JPEG, it is a failed capture.
  TEST_ASSERT_FALSE(camera::jpegFits(0));
}

void test_camera_base64_length(void) {
  // Standard formula: 4 characters for every 3 input bytes, rounding up.
  // Verified against the three base64 padding cases.
  TEST_ASSERT_EQUAL(4u, camera::base64Length(1));   // 1 byte -> 1 group with padding
  TEST_ASSERT_EQUAL(4u, camera::base64Length(2));
  TEST_ASSERT_EQUAL(4u, camera::base64Length(3));   // 3 bytes -> 1 exact group
  TEST_ASSERT_EQUAL(8u, camera::base64Length(4));
}

void test_camera_base64_max_covers_jpeg_max(void) {
  // The PSRAM buffer must hold the base64 of the largest accepted JPEG, PLUS
  // the final null that the firmware adds by hand (mbedtls does not write it).
  // If this fails, captureBase64() would write outside the buffer.
  const size_t required = camera::base64Length(camera::JPEG_MAX_BYTES) + 1;
  TEST_ASSERT_TRUE(required <= camera::BASE64_MAX_BYTES);
}

void test_camera_json_body_max_covers_image_plus_metadata(void) {
  // The whole body (128 KB) must leave plenty of room for the image's base64
  // (~87 KB) plus the metrics and the rest of the JSON.
  TEST_ASSERT_TRUE(camera::BASE64_MAX_BYTES < camera::JSON_BODY_MAX_BYTES);
  const size_t metadataMargin = camera::JSON_BODY_MAX_BYTES - camera::BASE64_MAX_BYTES;
  TEST_ASSERT_TRUE(metadataMargin > 1024);  // plenty for reading+ids
}

// ---------------------------------------------------------------------------
// Photometer -- pure math of the A-B-A measurement
// ---------------------------------------------------------------------------
void test_evaluateContribution_valid_when_drift_is_small(void) {
  // Ambient light stable at 40 (two nearly equal off measurements), the strip
  // contributes clearly above that drift.
  const photometer::Contribution r = photometer::evaluateContribution(40.0f, 62.0f, 40.4f);
  TEST_ASSERT_TRUE(r.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.2f, r.natural);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 21.8f, r.artificial);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.4f,  r.drift);
}

void test_evaluateContribution_invalid_when_drift_dominates(void) {
  // The real case from the light diagnostic: a cloud passed during the test and
  // the ambient light moved more than the strip contributed -- the number means nothing.
  const photometer::Contribution r = photometer::evaluateContribution(40.0f, 45.0f, 30.0f);
  TEST_ASSERT_FALSE(r.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, r.drift);      // |30-40|
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, r.artificial);  // 45 - 35
}

void test_evaluateContribution_invalid_with_negative_artificial_and_larger_drift(void) {
  // Turning the strip on "darkened" the measurement (possible if the scene
  // brightened right between a1 and the on measurement) and the drift on top
  // is larger: none of this can be read as "the strip works backwards".
  const photometer::Contribution r = photometer::evaluateContribution(50.0f, 48.0f, 65.0f);
  TEST_ASSERT_FALSE(r.valid);
  TEST_ASSERT_TRUE(r.artificial < 0.0f);
}

// ---------------------------------------------------------------------------
// OTA -- version comparison and confirmation state machine (net/ota_version.h)
// ---------------------------------------------------------------------------
void test_compareVersion_greater_less_equal(void) {
  TEST_ASSERT_TRUE(ota::compareVersion("0.2.1", "0.2.0") > 0);
  TEST_ASSERT_TRUE(ota::compareVersion("0.2.0", "0.2.1") < 0);
  TEST_ASSERT_EQUAL(0, ota::compareVersion("0.2.0", "0.2.0"));
  TEST_ASSERT_TRUE(ota::compareVersion("1.0.0", "0.9.9") > 0);
}

void test_compareVersion_leading_zeros(void) {
  // A string comparison would say "0.9.0" > "0.10.0" ('9' weighs more than
  // '1'): exactly the error compareVersion() exists to avoid.
  TEST_ASSERT_TRUE(ota::compareVersion("0.9.0", "0.10.0") < 0);
  TEST_ASSERT_TRUE(ota::compareVersion("0.10.0", "0.9.0") > 0);
}

void test_confirmOta_keeps_waiting_below_the_limit(void) {
  TEST_ASSERT_EQUAL(ota::OtaState::KEEP_WAITING,
                    ota::confirmOta(5000, 5000));
}

void test_confirmOta_reverts_after_the_renewable_deadline_runs_out(void) {
  // Just booted (small msSinceStartup, far below the absolute cap) but with
  // not a single readable response for more than OTA_CONFIRM_DEADLINE_MS: the
  // firmware is not getting anywhere.
  TEST_ASSERT_EQUAL(ota::OtaState::REVERT,
                    ota::confirmOta(200000, OTA_CONFIRM_DEADLINE_MS));
}

void test_confirmOta_a_readable_response_renews_the_deadline(void) {
  // A long time since boot (below the absolute cap), but the LAST readable
  // response was a moment ago: the backend is alive, it just took a while to
  // come up after the deployment.
  TEST_ASSERT_EQUAL(ota::OtaState::KEEP_WAITING,
                    ota::confirmOta(600000, 1000));
}

void test_confirmOta_reverts_when_max_deadline_runs_out_even_with_readable_responses(void) {
  // Absolute cap, NOT renewable: even if /hello had just answered something
  // readable, 900 s since boot without a real confirmation means "this is not
  // going to happen" -- it protects against a /hello that never says
  // recognized:true with the new version.
  TEST_ASSERT_EQUAL(ota::OtaState::REVERT,
                    ota::confirmOta(OTA_CONFIRM_DEADLINE_MAX_MS, 10));
}

// ---------------------------------------------------------------------------
// MQTT credentials -- own credential first, shared one only if the broker rejects it
// ---------------------------------------------------------------------------
using network::mqtt::Credential;
using network::mqtt::Selector;

void test_mqtt_cred_with_own_the_own_is_used(void) {
  Selector s;
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, 1000));
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, false, 1000));
}

void test_mqtt_cred_without_own_the_shared_is_used(void) {
  Selector s;
  TEST_ASSERT_EQUAL((int)Credential::SHARED, (int)network::mqtt::choose(s, false, true, 1000));
}

void test_mqtt_cred_with_none_no_attempt(void) {
  Selector s;
  TEST_ASSERT_EQUAL((int)Credential::NONE, (int)network::mqtt::choose(s, false, false, 1000));
}

void test_mqtt_cred_only_a_credentials_rejection_switches_to_the_shared(void) {
  // 4 = bad credentials, 5 = not authorized: the credential's fault.
  TEST_ASSERT_TRUE(network::mqtt::isCredentialsRejection(4));
  TEST_ASSERT_TRUE(network::mqtt::isCredentialsRejection(5));
  // -4 timeout, -3 connection lost, -2 no TCP/TLS, -1 disconnected, 1-3 server: NOT its fault.
  const int others[] = {-4, -3, -2, -1, 0, 1, 2, 3};
  for (int state : others) {
    Selector s;
    TEST_ASSERT_FALSE(network::mqtt::isCredentialsRejection(state));
    network::mqtt::recordAttempt(s, Credential::OWN, false, state, 5000);
    TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, 5001));
  }
}

void test_mqtt_cred_rejected_own_falls_back_to_the_shared(void) {
  Selector s;
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, 5000);
  TEST_ASSERT_EQUAL((int)Credential::SHARED, (int)network::mqtt::choose(s, true, true, 5001));
  // A failing shared credential parks nothing: the rejection is only recorded for the own one.
  network::mqtt::recordAttempt(s, Credential::SHARED, false, 4, 6000);
  TEST_ASSERT_EQUAL((int)Credential::SHARED, (int)network::mqtt::choose(s, true, true, 6001));
}

void test_mqtt_cred_rejected_without_shared_keeps_the_own(void) {
  Selector s;
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, 5000);
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, false, 5001));
}

void test_mqtt_cred_own_is_retried_after_the_deadline_without_a_fast_loop(void) {
  Selector s;
  const uint32_t t0 = 1000;
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, t0);
  // For the whole period the shared one rules: no attempt goes back to the own one earlier.
  TEST_ASSERT_EQUAL((int)Credential::SHARED, (int)network::mqtt::choose(s, true, true, t0 + 1));
  TEST_ASSERT_EQUAL((int)Credential::SHARED, (int)network::mqtt::choose(s, true, true, t0 + network::mqtt::OWN_RETRY_MS - 1));
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, t0 + network::mqtt::OWN_RETRY_MS));
}

void test_mqtt_cred_deadline_survives_millis_overflow(void) {
  Selector s;
  const uint32_t t0 = 0xFFFFFF00u;   // 256 ms before overflow
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, t0);
  const uint32_t shortlyAfter = t0 + 1000u;   // already overflowed: small value
  TEST_ASSERT_TRUE(shortlyAfter < t0);
  TEST_ASSERT_EQUAL((int)Credential::SHARED, (int)network::mqtt::choose(s, true, true, shortlyAfter));
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, t0 + network::mqtt::OWN_RETRY_MS + 1u));
}

void test_mqtt_cred_own_is_retried_after_more_than_24_days_parked(void) {
  // More than 2^31 ms (24.8 days): a signed subtraction would go negative and the own credential would never come back.
  Selector s;
  const uint32_t t0 = 1000;
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, t0);
  const uint32_t thirtyDays = 30UL * 24UL * 3600UL * 1000UL;
  TEST_ASSERT_TRUE(thirtyDays > 0x7FFFFFFFu);
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, t0 + thirtyDays));
}

void test_mqtt_cred_connecting_with_the_own_clears_the_rejection(void) {
  Selector s;
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, 1000);
  network::mqtt::recordAttempt(s, Credential::OWN, true, 0, 1000 + network::mqtt::OWN_RETRY_MS);
  TEST_ASSERT_FALSE(s.ownRejected);
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, 2000 + network::mqtt::OWN_RETRY_MS));
}

void test_mqtt_cred_a_new_token_resets_the_selector(void) {
  Selector s;
  network::mqtt::recordAttempt(s, Credential::OWN, false, 5, 1000);
  network::mqtt::restart(s);
  TEST_ASSERT_EQUAL((int)Credential::OWN, (int)network::mqtt::choose(s, true, true, 1001));
}


// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// The infrared lamp: timer, restart, steps and learning
// ---------------------------------------------------------------------------
using namespace arms::remote;

void test_light_value_zero_is_held_without_timer(void) {
  uint32_t ms = 99;
  TEST_ASSERT_EQUAL(PlanOn::HELD, scheduleOn(0.0f, ms));
  TEST_ASSERT_EQUAL_UINT32(0u, ms);
  TEST_ASSERT_EQUAL(PlanOn::HELD, scheduleOn(NAN, ms));
  TEST_ASSERT_EQUAL(PlanOn::HELD, scheduleOn(-5.0f, ms));   // garbage: never starts a timer
}

void test_light_positive_value_arms_timer_in_ms(void) {
  uint32_t ms = 0;
  TEST_ASSERT_EQUAL(PlanOn::TIMED, scheduleOn(120.0f, ms));
  TEST_ASSERT_EQUAL_UINT32(120000u, ms);
  TEST_ASSERT_EQUAL(PlanOn::TIMED, scheduleOn(0.0001f, ms));
  TEST_ASSERT_EQUAL_UINT32(1u, ms);   // never 0: it would be a disguised "held"
}

void test_light_16_hour_ceiling_fits_and_is_clamped(void) {
  uint32_t ms = 0;
  TEST_ASSERT_EQUAL(PlanOn::TIMED, scheduleOn(57600.0f, ms));
  TEST_ASSERT_EQUAL_UINT32(57600000u, ms);
  TEST_ASSERT_TRUE(LIGHT_CEILING_S <= 65535u);   // fits in a uint16_t
  scheduleOn(1000000.0f, ms);              // above it: clamped, does not overflow
  TEST_ASSERT_EQUAL_UINT32(57600000u, ms);
}

void test_light_timer_expires_exactly_at_its_duration(void) {
  TEST_ASSERT_FALSE(hasExpired(1000u + 119999u, 1000u, 120000u));
  TEST_ASSERT_TRUE(hasExpired(1000u + 120000u, 1000u, 120000u));
  TEST_ASSERT_TRUE(hasExpired(1000u + 500000u, 1000u, 120000u));
  TEST_ASSERT_EQUAL_UINT32(60000u, remainingMs(1000u + 60000u, 1000u, 120000u));
  TEST_ASSERT_EQUAL_UINT32(0u, remainingMs(1000u + 130000u, 1000u, 120000u));
}

void test_light_timer_survives_millis_overflow(void) {
  // millis() wraps around after 49.7 days. A 16 h timer is armed 1 min before
  // the overflow: it must expire at 16 real hours, neither earlier nor later.
  const uint32_t start = 0xFFFFFFFFu - 60000u + 1u;   // 60 s before the wraparound
  const uint32_t dur = 57600000u;
  TEST_ASSERT_FALSE(hasExpired(start + 1000u, start, dur));               // already wrapped, 1 s has passed
  TEST_ASSERT_FALSE(hasExpired(start + dur - 1u, start, dur));
  TEST_ASSERT_TRUE(hasExpired(start + dur, start, dur));
  TEST_ASSERT_EQUAL_UINT32(60000u, elapsedMs(0u, start));            // right at the wraparound
}

void test_light_unsigned_arithmetic_does_not_fail_after_24_days(void) {
  // With int32_t, (now - start) changes sign at 2^31 ms = 24.8 days and an
  // "already expired" would be read as "time remains". Here everything is
  // uint32_t: after 30 days a 16 h timer expired long ago...
  const uint32_t thirty_days = 30u * 24u * 3600u * 1000u;   // 2.59e9 > 2^31
  TEST_ASSERT_TRUE(thirty_days > 0x7FFFFFFFu);
  TEST_ASSERT_TRUE(hasExpired(thirty_days, 0u, 57600000u));
  TEST_ASSERT_EQUAL_UINT32(thirty_days, elapsedMs(thirty_days, 0u));
  // ...and a learning window opened 30 days ago is not "in the future".
  TEST_ASSERT_EQUAL_UINT32(0u, remainingMs(thirty_days, 0u, 30000u));
  // The opposite case: it does not expire early even if the start is past 2^31.
  const uint32_t start = 0x90000000u;
  TEST_ASSERT_FALSE(hasExpired(start + 1000u, start, 57600000u));
}

void test_light_startup_decision_without_deadline(void) {
  const SavedDeadline nothing = { false, 0, 0 };
  TEST_ASSERT_EQUAL(Startup::NOTHING, decideStartup(nothing, 1794571200u, 5000u).action);
  TEST_ASSERT_EQUAL(Startup::NOTHING, decideStartup(nothing, 0u, 999999u).action);
}

void test_light_startup_decision_already_expired_deadline_turns_off(void) {
  const SavedDeadline p = { true, 1794571200u, 1794567600u };
  StartupDecision d = decideStartup(p, 1794571200u + 1u, 20000u);
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, d.action);
  d = decideStartup(p, 1794571200u, 20000u);   // exactly at the deadline second
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, d.action);
  d = decideStartup(p, 1794571200u + 86400u, 20000u);
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, d.action);
}

void test_light_startup_decision_current_deadline_rearms_the_rest(void) {
  const SavedDeadline p = { true, 1794571200u, 1794567600u };
  const StartupDecision d = decideStartup(p, 1794571200u - 90u, 20000u);
  TEST_ASSERT_EQUAL(Startup::REARM, d.action);
  TEST_ASSERT_EQUAL_UINT32(90u, d.remaining_s);
}

void test_light_startup_decision_without_time_waits_then_turns_off(void) {
  const SavedDeadline p = { true, 1794571200u, 1794567600u };
  TEST_ASSERT_EQUAL(Startup::WAIT_FOR_TIME, decideStartup(p, 0u, 0u).action);
  TEST_ASSERT_EQUAL(Startup::WAIT_FOR_TIME, decideStartup(p, 0u, STARTUP_TIME_WAIT_MS - 1u).action);
  // Past the cap without NTP, turn off: the safe direction.
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, decideStartup(p, 0u, STARTUP_TIME_WAIT_MS).action);
  // And if the time arrives in time, the time rules.
  TEST_ASSERT_EQUAL(Startup::REARM, decideStartup(p, 1794571200u - 10u, STARTUP_TIME_WAIT_MS - 1u).action);
}

void test_light_startup_decision_saved_deadline_without_real_time_turns_off(void) {
  // It was saved without NTP (end 0): it is not known when it ended.
  const SavedDeadline p = { true, 0u, 0u };
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, decideStartup(p, 1794571200u, 5000u).action);
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, decideStartup(p, 0u, 5000u).action);
}

void test_light_startup_decision_inconsistent_deadline_turns_off(void) {
  // The end is more than 16 h + 60 s in the future: the clock does not add up
  // (it was saved with a wrong time). It is not trusted: turn off.
  const uint32_t now = 1794571200u;
  const SavedDeadline farOff = { true, now + LIGHT_CEILING_S + CLOCK_MARGIN_S + 1u, now };
  TEST_ASSERT_EQUAL(Startup::TURN_OFF, decideStartup(farOff, now, 1000u).action);
  const SavedDeadline atLimit = { true, now + LIGHT_CEILING_S, now };
  const StartupDecision d = decideStartup(atLimit, now, 1000u);
  TEST_ASSERT_EQUAL(Startup::REARM, d.action);
  TEST_ASSERT_EQUAL_UINT32(LIGHT_CEILING_S, d.remaining_s);
}

void test_light_end_epoch_without_time_does_not_invent_a_deadline(void) {
  TEST_ASSERT_EQUAL_UINT32(0u, endEpoch(0u, 600u));
  TEST_ASSERT_EQUAL_UINT32(1794571200u + 600u, endEpoch(1794571200u, 600u));
}

void test_light_dim_only_1_to_5_steps(void) {
  TEST_ASSERT_FALSE(validSteps(0));
  for (int p = 1; p <= 5; p++) TEST_ASSERT_TRUE(validSteps(p));
  TEST_ASSERT_FALSE(validSteps(6));
  TEST_ASSERT_FALSE(validSteps(-1));
}

void test_light_5_step_dim_fits_comfortably_in_the_30_s_sweep(void) {
  // 4 pauses + 5 emissions (~0.1 s) << the server's 30 s sweep.
  const uint32_t worst = 4u * STEP_PAUSE_MS + 5u * 150u;
  TEST_ASSERT_TRUE(worst < 3000u);
}

void test_learning_window_counts_without_blocking_and_expires(void) {
  LearningWindow v;
  TEST_ASSERT_FALSE(v.expired(1000u));   // not opened, so it does not expire
  v.open(1000u, 20u);
  TEST_ASSERT_TRUE(v.active);
  TEST_ASSERT_FALSE(v.expired(1000u + 19999u));
  TEST_ASSERT_TRUE(v.expired(1000u + 20000u));
  v.close();
  TEST_ASSERT_FALSE(v.expired(1000u + 99999u));   // closed: there is no timeout left to report
}

void test_learning_window_survives_overflow(void) {
  LearningWindow v;
  v.open(0xFFFFFFFFu - 5000u, 30u);   // opened 5 s before the millis() wraparound
  TEST_ASSERT_FALSE(v.expired(10000u));          // 15 s elapsed
  TEST_ASSERT_TRUE(v.expired(25000u + 1u));      // 30 s elapsed
}

void test_learning_a_new_request_reopens_the_window(void) {
  LearningWindow v;
  v.open(0u, 5u);
  v.open(4000u, 30u);   // the new one cancels the previous one and starts from zero
  TEST_ASSERT_FALSE(v.expired(9000u));
  TEST_ASSERT_TRUE(v.expired(34000u));
}


// ---------------------------------------------------------------------------
// Timer shutoff verified with the camera, and stale arm_state
// ---------------------------------------------------------------------------
void test_shutoff_confirmed_if_light_drops_enough(void) {
  TEST_ASSERT_EQUAL(ShutoffTracking::CONFIRMED, decideAfterShutoff(true, 120.0f, 100.0f, 1));
  TEST_ASSERT_EQUAL(ShutoffTracking::CONFIRMED, decideAfterShutoff(true, 120.0f, 110.0f, 1));   // exactly the threshold (10)
}

void test_shutoff_reemits_if_light_does_not_drop_and_emissions_remain(void) {
  TEST_ASSERT_EQUAL(ShutoffTracking::REEMIT, decideAfterShutoff(true, 120.0f, 119.0f, 1));
  TEST_ASSERT_EQUAL(ShutoffTracking::REEMIT, decideAfterShutoff(true, 120.0f, 111.0f, 2));
  // A remote that toggles, with the lamp already off: the first frame turns it
  // ON (the light rises). That is not "dropped": it is re-emitted to turn it off again.
  TEST_ASSERT_EQUAL(ShutoffTracking::REEMIT, decideAfterShutoff(true, 40.0f, 130.0f, 1));
}

void test_shutoff_after_third_emission_stays_unconfirmed(void) {
  TEST_ASSERT_EQUAL_UINT8(3, SHUTOFF_EMISSIONS_MAX);   // the first one + 2 retries
  TEST_ASSERT_EQUAL(ShutoffTracking::UNCONFIRMED, decideAfterShutoff(true, 120.0f, 120.0f, 3));
  TEST_ASSERT_EQUAL(ShutoffTracking::UNCONFIRMED, decideAfterShutoff(true, 120.0f, 120.0f, 4));
  // But if it does drop on the third, it is confirmed.
  TEST_ASSERT_EQUAL(ShutoffTracking::CONFIRMED, decideAfterShutoff(true, 130.0f, 40.0f, 3));
}

void test_shutoff_without_measurement_emits_once_as_before(void) {
  TEST_ASSERT_EQUAL(ShutoffTracking::NO_MEASUREMENT, decideAfterShutoff(false, 0.0f, 0.0f, 1));
  TEST_ASSERT_EQUAL(ShutoffTracking::NO_MEASUREMENT, decideAfterShutoff(true, NAN, 100.0f, 1));
  TEST_ASSERT_EQUAL(ShutoffTracking::NO_MEASUREMENT, decideAfterShutoff(true, 100.0f, NAN, 1));
}

void test_arm_state_pending_is_peeked_and_consumed(void) {
  PendingChange c;
  LightChange v;
  TEST_ASSERT_FALSE(c.peek(v));
  c.set(false, false, 0, 0);
  TEST_ASSERT_TRUE(c.peek(v));
  TEST_ASSERT_TRUE(c.peek(v));          // peeking does NOT consume: without MQTT it is retried
  TEST_ASSERT_FALSE(v.isOn);
  c.consume();
  TEST_ASSERT_FALSE(c.peek(v));
}

void test_arm_state_old_does_not_survive_a_new_order(void) {
  PendingChange c;
  LightChange v;
  c.set(false, false, 0, 0);         // the timer expired without MQTT: "off" pending
  c.invalidate();                       // an `on` (or off/press) arrives: the "off" is no longer true
  TEST_ASSERT_FALSE(c.peek(v));
  c.set(true, false, 1794571200u, 1794578400u);   // and a new one IS stored
  TEST_ASSERT_TRUE(c.peek(v));
  TEST_ASSERT_TRUE(v.isOn);
  TEST_ASSERT_EQUAL_UINT32(1794578400u, v.until);
}

void test_arm_state_unknown_when_shutoff_is_not_confirmed(void) {
  PendingChange c;
  LightChange v;
  c.set(false, true, 0, 0);
  TEST_ASSERT_TRUE(c.peek(v));
  TEST_ASSERT_TRUE(v.unknown);
  TEST_ASSERT_FALSE(v.isOn);
}

// ---------------------------------------------------------------------------
// Per-arm ceilings and the pump and fan state machine
// ---------------------------------------------------------------------------
void test_compiled_ceilings_per_arm(void) {
  // These numbers are the same as the server's hard ceilings per arm.
  TEST_ASSERT_EQUAL_UINT32(300,   limits::compiledCeiling("valve"));
  TEST_ASSERT_EQUAL_UINT32(3600,  limits::compiledCeiling("fan"));
  TEST_ASSERT_EQUAL_UINT32(57600, limits::compiledCeiling("light"));
  TEST_ASSERT_EQUAL_UINT32(3600,  limits::compiledCeiling("heater"));
  TEST_ASSERT_EQUAL_UINT32(3600,  limits::compiledCeiling("doser"));
  TEST_ASSERT_EQUAL_UINT32(3600,  limits::compiledCeiling("canopy"));
  TEST_ASSERT_EQUAL_UINT32(3600,  limits::compiledCeiling("made_up"));
  TEST_ASSERT_EQUAL_UINT32(3600,  limits::compiledCeiling(nullptr));
}

void test_effective_ceiling_unconfigured_is_the_compiled_one(void) {
  TEST_ASSERT_EQUAL_UINT32(300, limits::effectiveCeiling(300, 0));
  TEST_ASSERT_EQUAL_UINT32(3600, limits::effectiveCeiling(3600, 0));
}

void test_effective_ceiling_configured_lowers_but_never_raises(void) {
  TEST_ASSERT_EQUAL_UINT32(40,  limits::effectiveCeiling(300, 40));
  TEST_ASSERT_EQUAL_UINT32(300, limits::effectiveCeiling(300, 300));
  TEST_ASSERT_EQUAL_UINT32(300, limits::effectiveCeiling(300, 301));    // it does not rise
  TEST_ASSERT_EQUAL_UINT32(300, limits::effectiveCeiling(300, 99999));  // not even with garbage
  TEST_ASSERT_EQUAL_UINT32(1,   limits::effectiveCeiling(3600, 1));
}

void test_evaluate_a_pulse(void) {
  using limits::Verdict;
  TEST_ASSERT_TRUE(limits::evaluate(10.0f, 300) == Verdict::ACCEPTED);
  TEST_ASSERT_TRUE(limits::evaluate(300.0f, 300) == Verdict::ACCEPTED);      // the exact ceiling fits
  TEST_ASSERT_TRUE(limits::evaluate(300.1f, 300) == Verdict::OVER_CEILING);
  TEST_ASSERT_TRUE(limits::evaluate(61.0f, 60) == Verdict::OVER_CEILING);  // configured ceiling
  TEST_ASSERT_TRUE(limits::evaluate(0.0f, 300) == Verdict::INVALID);        // never held
  TEST_ASSERT_TRUE(limits::evaluate(-5.0f, 300) == Verdict::INVALID);
  TEST_ASSERT_TRUE(limits::evaluate(NAN, 300) == Verdict::INVALID);
  TEST_ASSERT_TRUE(limits::evaluate(INFINITY, 300) == Verdict::INVALID);
  TEST_ASSERT_TRUE(limits::evaluate(0.0004f, 300) == Verdict::INVALID);     // less than 1 ms
  TEST_ASSERT_EQUAL_UINT32(2500, limits::deadlineMs(2.5f));
  TEST_ASSERT_EQUAL_UINT32(300000, limits::deadlineMs(300.0f));
}

void test_pulse_full_cycle_with_measured_duration(void) {
  pulse::Pulse p;
  TEST_ASSERT_TRUE(p.state() == pulse::State::FREE);
  TEST_ASSERT_TRUE(p.request(10.0f, 300, "d-1", 1000) == pulse::Decision::ACCEPTED);
  TEST_ASSERT_TRUE(p.running());
  TEST_ASSERT_EQUAL_UINT32(10000, p.deadlineMs());
  const char* id = nullptr; uint32_t dur = 0;
  TEST_ASSERT_FALSE(p.peekEnd(id, dur));            // there is no end to report yet
  p.done(11003);                               // the timer took 3 ms too long
  TEST_ASSERT_TRUE(p.state() == pulse::State::FINISHED);
  TEST_ASSERT_TRUE(p.peekEnd(id, dur));
  TEST_ASSERT_EQUAL_STRING("d-1", id);
  TEST_ASSERT_EQUAL_UINT32(10003, dur);            // MEASURED, not the requested one
  TEST_ASSERT_TRUE(p.peekEnd(id, dur));             // peekEnd does not consume (without MQTT it is retried)
  p.ackPublished();
  TEST_ASSERT_TRUE(p.state() == pulse::State::FREE);
  TEST_ASSERT_FALSE(p.peekEnd(id, dur));
}

void test_pulse_over_the_ceiling_does_not_start(void) {
  pulse::Pulse p;
  TEST_ASSERT_TRUE(p.request(301.0f, 300, "d", 0) == pulse::Decision::OVER_CEILING);
  TEST_ASSERT_TRUE(p.state() == pulse::State::FREE);
  TEST_ASSERT_TRUE(p.request(0.0f, 300, "d", 0) == pulse::Decision::INVALID);
  TEST_ASSERT_TRUE(p.request(5.0f, 300, "", 0) == pulse::Decision::INVALID);
  TEST_ASSERT_TRUE(p.request(5.0f, 300, nullptr, 0) == pulse::Decision::INVALID);
  char tooLong[60]; memset(tooLong, 'x', sizeof(tooLong)); tooLong[59] = '\0';
  TEST_ASSERT_TRUE(p.request(5.0f, 300, tooLong, 0) == pulse::Decision::INVALID);   // not truncated
  TEST_ASSERT_TRUE(p.state() == pulse::State::FREE);
}

void test_pulse_new_order_while_running_is_rejected_and_extends_nothing(void) {
  pulse::Pulse p;
  TEST_ASSERT_TRUE(p.request(100.0f, 300, "first", 0) == pulse::Decision::ACCEPTED);
  // Chaining to get past the ceiling: each one is rejected and the deadline stays the first one's.
  TEST_ASSERT_TRUE(p.request(100.0f, 300, "second", 50000) == pulse::Decision::BUSY);
  TEST_ASSERT_TRUE(p.request(300.0f, 300, "third", 99000) == pulse::Decision::BUSY);
  TEST_ASSERT_EQUAL_UINT32(100000, p.deadlineMs());
  p.done(100000);
  const char* id = nullptr; uint32_t dur = 0;
  TEST_ASSERT_TRUE(p.peekEnd(id, dur));
  TEST_ASSERT_EQUAL_STRING("first", id);
  TEST_ASSERT_EQUAL_UINT32(100000, dur);
}

void test_pulse_finished_without_ack_stays_busy(void) {
  // Until the deferred ACK goes out, another order cannot overwrite the decision_id.
  pulse::Pulse p;
  p.request(5.0f, 300, "a", 0);
  p.done(5000);
  TEST_ASSERT_TRUE(p.request(5.0f, 300, "b", 6000) == pulse::Decision::BUSY);
  p.ackPublished();
  TEST_ASSERT_TRUE(p.request(5.0f, 300, "b", 6000) == pulse::Decision::ACCEPTED);
}

void test_pulse_done_without_running_does_nothing(void) {
  pulse::Pulse p;
  p.done(123);
  TEST_ASSERT_TRUE(p.state() == pulse::State::FREE);
  p.ackPublished();
  TEST_ASSERT_TRUE(p.state() == pulse::State::FREE);
}

void test_pulse_safety_net_only_after_deadline_plus_margin(void) {
  pulse::Pulse p;
  p.request(10.0f, 300, "d", 5000);
  TEST_ASSERT_FALSE(p.expired(14999, 1000));
  TEST_ASSERT_FALSE(p.expired(15999, 1000));
  TEST_ASSERT_TRUE(p.expired(16000, 1000));
  p.done(15000);
  TEST_ASSERT_FALSE(p.expired(99999, 1000));   // already closed: there is nothing to switch off
}

void test_pulse_survives_millis_overflow(void) {
  pulse::Pulse p;
  const uint32_t start = 0xFFFFFFFFu - 2000u;   // 2 s before the wraparound
  TEST_ASSERT_TRUE(p.request(5.0f, 300, "d", start) == pulse::Decision::ACCEPTED);
  TEST_ASSERT_FALSE(p.expired(start + 5999u, 1000));
  TEST_ASSERT_TRUE(p.expired(start + 6000u, 1000));   // crosses 0 and keeps counting correctly
  p.done(start + 5003u);
  const char* id = nullptr; uint32_t dur = 0;
  TEST_ASSERT_TRUE(p.peekEnd(id, dur));
  TEST_ASSERT_EQUAL_UINT32(5003, dur);
}

void test_two_arms_at_once_have_independent_acks(void) {
  pulse::Pulse pump, fan;
  TEST_ASSERT_TRUE(pump.request(20.0f, 300, "pump-1", 0) == pulse::Decision::ACCEPTED);
  TEST_ASSERT_TRUE(fan.request(60.0f, 3600, "fan-1", 2000) == pulse::Decision::ACCEPTED);
  pump.done(20001);
  const char* id = nullptr; uint32_t dur = 0;
  TEST_ASSERT_TRUE(pump.peekEnd(id, dur));
  TEST_ASSERT_EQUAL_STRING("pump-1", id);
  TEST_ASSERT_TRUE(fan.running());       // the pump finishing does not affect the fan
  TEST_ASSERT_FALSE(fan.peekEnd(id, dur));
  fan.done(62010);
  TEST_ASSERT_TRUE(fan.peekEnd(id, dur));
  TEST_ASSERT_EQUAL_STRING("fan-1", id);
  TEST_ASSERT_EQUAL_UINT32(60010, dur);
}

void test_busy_rejection_is_busy_and_the_rest_error(void) {
  using pulse::Decision;
  TEST_ASSERT_EQUAL_STRING("busy",  pulse::resultAck(Decision::BUSY));
  TEST_ASSERT_EQUAL_STRING("error", pulse::resultAck(Decision::OVER_CEILING));
  TEST_ASSERT_EQUAL_STRING("error", pulse::resultAck(Decision::INVALID));
  pulse::Pulse p;
  p.request(100.0f, 300, "a", 0);
  TEST_ASSERT_EQUAL_STRING("busy", pulse::resultAck(p.request(5.0f, 300, "b", 10)));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_mqtt_cred_with_own_the_own_is_used);
  RUN_TEST(test_mqtt_cred_without_own_the_shared_is_used);
  RUN_TEST(test_mqtt_cred_with_none_no_attempt);
  RUN_TEST(test_mqtt_cred_only_a_credentials_rejection_switches_to_the_shared);
  RUN_TEST(test_mqtt_cred_rejected_own_falls_back_to_the_shared);
  RUN_TEST(test_mqtt_cred_rejected_without_shared_keeps_the_own);
  RUN_TEST(test_mqtt_cred_own_is_retried_after_the_deadline_without_a_fast_loop);
  RUN_TEST(test_mqtt_cred_deadline_survives_millis_overflow);
  RUN_TEST(test_mqtt_cred_own_is_retried_after_more_than_24_days_parked);
  RUN_TEST(test_mqtt_cred_connecting_with_the_own_clears_the_rejection);
  RUN_TEST(test_mqtt_cred_a_new_token_resets_the_selector);
  RUN_TEST(test_dht_all_zero_frame_is_discarded);
  RUN_TEST(test_dht_the_real_production_case_is_discarded);
  RUN_TEST(test_dht_a_genuine_measurement_is_accepted);
  RUN_TEST(test_dht_the_declared_range_edges_are_accepted);
  RUN_TEST(test_dht_outside_the_sensor_range_is_discarded);

  RUN_TEST(test_soil_dry_is_zero);
  RUN_TEST(test_soil_wet_is_100);
  RUN_TEST(test_soil_midpoint);
  RUN_TEST(test_soil_drier_than_air_is_clamped);
  RUN_TEST(test_soil_wetter_than_water_is_clamped);
  RUN_TEST(test_soil_inverted_calibration_gives_nan);
  RUN_TEST(test_soil_degenerate_calibration_gives_nan);
  RUN_TEST(test_light_relative);
  RUN_TEST(test_light_invalid_params);

  RUN_TEST(test_registry_empty);
  RUN_TEST(test_registry_add_and_lookup);
  RUN_TEST(test_registry_missing_arm_is_not_installed);
  RUN_TEST(test_registry_declared_but_not_installed);
  RUN_TEST(test_registry_updates_instead_of_duplicating);
  RUN_TEST(test_registry_full);
  RUN_TEST(test_registry_name_too_long);
  RUN_TEST(test_registry_nulls);
  RUN_TEST(test_result_names_arm);

  RUN_TEST(test_canopy_starts_moving);
  RUN_TEST(test_canopy_stops_at_the_limit_switch);
  RUN_TEST(test_canopy_timeout_cuts_the_motor);
  RUN_TEST(test_canopy_final_beats_timeout);
  RUN_TEST(test_canopy_final_state_is_stable);
  RUN_TEST(test_canopy_millis_overflow);
  RUN_TEST(test_canopy_elapsed_with_overflow);
  RUN_TEST(test_canopy_manual_stop);
  RUN_TEST(test_canopy_without_starting_moves_nothing);

  RUN_TEST(test_camera_real_jpeg_fits);
  RUN_TEST(test_camera_jpeg_at_the_limit_fits);
  RUN_TEST(test_camera_jpeg_above_the_limit_does_not_fit);
  RUN_TEST(test_camera_empty_jpeg_does_not_fit);
  RUN_TEST(test_camera_base64_length);
  RUN_TEST(test_camera_base64_max_covers_jpeg_max);
  RUN_TEST(test_camera_json_body_max_covers_image_plus_metadata);

  RUN_TEST(test_evaluateContribution_valid_when_drift_is_small);
  RUN_TEST(test_evaluateContribution_invalid_when_drift_dominates);
  RUN_TEST(test_evaluateContribution_invalid_with_negative_artificial_and_larger_drift);

  RUN_TEST(test_compareVersion_greater_less_equal);
  RUN_TEST(test_compareVersion_leading_zeros);
  RUN_TEST(test_confirmOta_keeps_waiting_below_the_limit);
  RUN_TEST(test_confirmOta_reverts_after_the_renewable_deadline_runs_out);
  RUN_TEST(test_confirmOta_a_readable_response_renews_the_deadline);
  RUN_TEST(test_confirmOta_reverts_when_max_deadline_runs_out_even_with_readable_responses);

  RUN_TEST(test_light_value_zero_is_held_without_timer);
  RUN_TEST(test_light_positive_value_arms_timer_in_ms);
  RUN_TEST(test_light_16_hour_ceiling_fits_and_is_clamped);
  RUN_TEST(test_light_timer_expires_exactly_at_its_duration);
  RUN_TEST(test_light_timer_survives_millis_overflow);
  RUN_TEST(test_light_unsigned_arithmetic_does_not_fail_after_24_days);
  RUN_TEST(test_light_startup_decision_without_deadline);
  RUN_TEST(test_light_startup_decision_already_expired_deadline_turns_off);
  RUN_TEST(test_light_startup_decision_current_deadline_rearms_the_rest);
  RUN_TEST(test_light_startup_decision_without_time_waits_then_turns_off);
  RUN_TEST(test_light_startup_decision_saved_deadline_without_real_time_turns_off);
  RUN_TEST(test_light_startup_decision_inconsistent_deadline_turns_off);
  RUN_TEST(test_light_end_epoch_without_time_does_not_invent_a_deadline);
  RUN_TEST(test_light_dim_only_1_to_5_steps);
  RUN_TEST(test_light_5_step_dim_fits_comfortably_in_the_30_s_sweep);
  RUN_TEST(test_learning_window_counts_without_blocking_and_expires);
  RUN_TEST(test_learning_window_survives_overflow);
  RUN_TEST(test_learning_a_new_request_reopens_the_window);
  RUN_TEST(test_shutoff_confirmed_if_light_drops_enough);
  RUN_TEST(test_shutoff_reemits_if_light_does_not_drop_and_emissions_remain);
  RUN_TEST(test_shutoff_after_third_emission_stays_unconfirmed);
  RUN_TEST(test_shutoff_without_measurement_emits_once_as_before);
  RUN_TEST(test_arm_state_pending_is_peeked_and_consumed);
  RUN_TEST(test_arm_state_old_does_not_survive_a_new_order);
  RUN_TEST(test_arm_state_unknown_when_shutoff_is_not_confirmed);

  RUN_TEST(test_compiled_ceilings_per_arm);
  RUN_TEST(test_effective_ceiling_unconfigured_is_the_compiled_one);
  RUN_TEST(test_effective_ceiling_configured_lowers_but_never_raises);
  RUN_TEST(test_evaluate_a_pulse);
  RUN_TEST(test_pulse_full_cycle_with_measured_duration);
  RUN_TEST(test_pulse_over_the_ceiling_does_not_start);
  RUN_TEST(test_pulse_new_order_while_running_is_rejected_and_extends_nothing);
  RUN_TEST(test_pulse_finished_without_ack_stays_busy);
  RUN_TEST(test_pulse_done_without_running_does_nothing);
  RUN_TEST(test_pulse_safety_net_only_after_deadline_plus_margin);
  RUN_TEST(test_pulse_survives_millis_overflow);
  RUN_TEST(test_two_arms_at_once_have_independent_acks);

  RUN_TEST(test_busy_rejection_is_busy_and_the_rest_error);

  return UNITY_END();
}
