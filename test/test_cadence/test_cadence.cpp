// ===========================================================================
// Tests for clock-aligned cadences, the heartbeat and buffer sizes.
//     pio test -e native
//
// The instants are real: 2026-11-13 00:00 UTC = 1794528000. Lisbon in November is on UTC
// (WET), so local 00:00 matches 00:00 UTC; the server computes the grids (per the server
// contract) and here they are taken as given.
// ===========================================================================
#include <unity.h>

#include <stdint.h>
#include <string.h>

#include "config/config.h"
#include "net/http_client.h"
#include "protocol/cadence.h"

using namespace protocol::cadence;
namespace lat = protocol::heartbeat;

static const uint32_t D0 = 1794528000u;       // 2026-11-13 00:00 UTC
static const uint32_t H  = 3600u;

// ---------------------------------------------------------------------------
// Constants that must not diverge
// ---------------------------------------------------------------------------
void test_interval_limit_is_2880_in_config_and_protocol(void) {
  TEST_ASSERT_EQUAL_UINT16(2880, INTERVAL_MIN_MAX);
  TEST_ASSERT_EQUAL_UINT16(INTERVAL_MIN_MAX, READ_INTERVAL_MIN_MAX);
  TEST_ASSERT_TRUE(intervalValid(1));
  TEST_ASSERT_TRUE(intervalValid(2880));
  TEST_ASSERT_FALSE(intervalValid(0));
  TEST_ASSERT_FALSE(intervalValid(2881));
  TEST_ASSERT_FALSE(intervalValid(-5));
}

void test_buffers_are_2_kb(void) {
  TEST_ASSERT_EQUAL_UINT32(2048, JSON_INPUT_BUFFER);
  TEST_ASSERT_EQUAL_UINT32(2048, BUFFER_MQTT);
  TEST_ASSERT_EQUAL_UINT32(JSON_INPUT_BUFFER, sizeof(((net::Response*)nullptr)->body));
  // BUFFER_MQTT fits in the uint16_t taken by PubSubClient::setBufferSize.
  TEST_ASSERT_TRUE(BUFFER_MQTT <= 65535);
}

// ---------------------------------------------------------------------------
// scheduleNext
// ---------------------------------------------------------------------------
void test_without_time_counts_from_now_and_carries_a_photo(void) {
  const Deadlines dl = { D0 + 6 * H, D0 + 12 * H };   // the server provided them, but there is no clock time
  const Schedule p = scheduleNext(0, 360, dl);
  TEST_ASSERT_EQUAL_UINT32(360u * 60u, p.waitS);
  TEST_ASSERT_TRUE(p.withPhoto);
  TEST_ASSERT_FALSE(p.alignedReading);
  TEST_ASSERT_FALSE(p.separatePhoto);
  // An unsynchronized clock (1970 epoch) counts as "no time".
  TEST_ASSERT_EQUAL_UINT32(30u * 60u, scheduleNext(12345, 30, dl).waitS);
}

void test_without_deadlines_behaves_as_before(void) {
  const Deadlines nothing = { 0, 0 };
  const Schedule p = scheduleNext(D0 + 100, 30, nothing);
  TEST_ASSERT_EQUAL_UINT32(1800, p.waitS);
  TEST_ASSERT_TRUE(p.withPhoto);
  TEST_ASSERT_FALSE(p.alignedReading);
}

void test_6_hours_aligns_to_the_grid_and_all_carry_a_photo(void) {
  // Delivered at 06:00:20 -> the server returns 12:00. No separate photo (interval < 8 h).
  const uint32_t now = D0 + 6 * H + 20;
  const Deadlines dl = { D0 + 12 * H, 0 };
  const Schedule p = scheduleNext(now, 360, dl);
  TEST_ASSERT_EQUAL_UINT32(6 * H - 20, p.waitS);
  TEST_ASSERT_TRUE(p.alignedReading);
  TEST_ASSERT_TRUE(p.withPhoto);
  TEST_ASSERT_FALSE(p.separatePhoto);
}

void test_6_hours_ignores_a_separate_photo_that_does_not_apply(void) {
  // The server would not send it; if it did arrive, with an interval < 8 h it is not used.
  const Deadlines dl = { D0 + 12 * H, D0 + 6 * H };
  const Schedule p = scheduleNext(D0 + 6 * H - 100, 360, dl);
  TEST_ASSERT_EQUAL_UINT32(6 * H + 100, p.waitS);
  TEST_ASSERT_TRUE(p.withPhoto);
}

void test_8_hours_measurement_goes_without_photo_and_photo_at_12(void) {
  // Delivered at 00:00:15; next measurement at 08:00; photo at 12:00 -> the measurement goes without a photo.
  const uint32_t now = D0 + 15;
  const Deadlines dl = { D0 + 8 * H, D0 + 12 * H };
  Schedule p = scheduleNext(now, 480, dl);
  TEST_ASSERT_EQUAL_UINT32(8 * H - 15, p.waitS);
  TEST_ASSERT_FALSE(p.withPhoto);
  TEST_ASSERT_TRUE(p.separatePhoto);
  TEST_ASSERT_TRUE(p.alignedReading);
  // Delivered at 08:00:10: the next measurement (16:00) comes AFTER the photo (12:00): the node
  // must wake at 12:00, and with a photo.
  const Deadlines dl2 = { D0 + 16 * H, D0 + 12 * H };
  p = scheduleNext(D0 + 8 * H + 10, 480, dl2);
  TEST_ASSERT_EQUAL_UINT32(4 * H - 10, p.waitS);
  TEST_ASSERT_TRUE(p.withPhoto);
  // Delivered at 12:00:10: measurement at 16:00, photo tomorrow -> no photo.
  const Deadlines dl3 = { D0 + 16 * H, D0 + 36 * H };
  p = scheduleNext(D0 + 12 * H + 10, 480, dl3);
  TEST_ASSERT_EQUAL_UINT32(4 * H - 10, p.waitS);
  TEST_ASSERT_FALSE(p.withPhoto);
}

void test_24_hours_measurement_and_photo_coincide_and_are_a_single_reading_with_photo(void) {
  const uint32_t now = D0 + 12 * H + 20;
  const Deadlines dl = { D0 + 36 * H, D0 + 36 * H };
  const Schedule p = scheduleNext(now, 1440, dl);
  TEST_ASSERT_EQUAL_UINT32(24 * H - 20, p.waitS);
  TEST_ASSERT_TRUE(p.withPhoto);
  TEST_ASSERT_TRUE(p.separatePhoto);
  // With 30 s between the two (odd clock) they are still the same reading.
  const Deadlines closeBy = { D0 + 36 * H, D0 + 36 * H + 30 };
  const Schedule q = scheduleNext(now, 1440, closeBy);
  TEST_ASSERT_TRUE(q.withPhoto);
  TEST_ASSERT_EQUAL_UINT32(24 * H - 20, q.waitS);
}

void test_48_hours_reading_at_48_and_daily_photo_in_between(void) {
  // Reading on the 13th at 12:00:20; next on the 15th at 12:00; daily photo tomorrow at 12:00.
  const uint32_t now = D0 + 12 * H + 20;
  const Deadlines dl = { D0 + 60 * H, D0 + 36 * H };
  Schedule p = scheduleNext(now, 2880, dl);
  TEST_ASSERT_EQUAL_UINT32(24 * H - 20, p.waitS);   // wakes up for the photo
  TEST_ASSERT_TRUE(p.withPhoto);
  // After the photo on the 14th: measurement on the 15th (at 12:00, same time as the photo) -> with photo.
  const Deadlines dl2 = { D0 + 60 * H, D0 + 60 * H };
  p = scheduleNext(D0 + 36 * H + 20, 2880, dl2);
  TEST_ASSERT_EQUAL_UINT32(24 * H - 20, p.waitS);
  TEST_ASSERT_TRUE(p.withPhoto);
}

void test_reading_deadline_in_the_past_is_not_used_and_does_not_measure_now(void) {
  const Deadlines dl = { D0 + 100, 0 };
  const Schedule p = scheduleNext(D0 + 200, 360, dl);
  TEST_ASSERT_EQUAL_UINT32(360u * 60u, p.waitS);   // counts from now; never 0 s
  TEST_ASSERT_FALSE(p.alignedReading);
  // Same with "now" exactly equal: it is not in the future.
  TEST_ASSERT_FALSE(scheduleNext(D0 + 100, 360, dl).alignedReading);
}

void test_reading_deadline_too_far_is_not_used(void) {
  // 6 h -> bound of 9 h. 10 h ahead betrays an odd clock.
  Deadlines dl = { D0 + 10 * H, 0 };
  Schedule p = scheduleNext(D0, 360, dl);
  TEST_ASSERT_FALSE(p.alignedReading);
  TEST_ASSERT_EQUAL_UINT32(6 * H, p.waitS);
  // 9 h is accepted (within 1.5 intervals).
  dl.next_read_at = D0 + 9 * H;
  p = scheduleNext(D0, 360, dl);
  TEST_ASSERT_TRUE(p.alignedReading);
  TEST_ASSERT_EQUAL_UINT32(9 * H, p.waitS);
  dl.next_read_at = D0 + 9 * H + 1;
  TEST_ASSERT_FALSE(scheduleNext(D0, 360, dl).alignedReading);
  // A deadline from another year is not accepted either, with 48 h (bound 72 h).
  dl.next_read_at = D0 + 400u * 24u * H;
  TEST_ASSERT_FALSE(scheduleNext(D0, 2880, dl).alignedReading);
}

void test_daylight_saving_change_day_fits_the_bound(void) {
  // 24 h with a clock change: 25 h between two local 12:00s (bound 36 h). 48 h: 49 h (bound 72 h).
  const Deadlines a = { D0 + 25 * H, 0 };
  TEST_ASSERT_TRUE(scheduleNext(D0, 1440, a).alignedReading);
  const Deadlines b = { D0 + 49 * H, 0 };
  TEST_ASSERT_TRUE(scheduleNext(D0, 2880, b).alignedReading);
}

void test_unusable_photo_deadline_leaves_photo_in_all(void) {
  // Photo in the past, or more than 26 h away: it is ignored and every reading carries a photo.
  Deadlines dl = { D0 + 8 * H, D0 - 10 };
  Schedule p = scheduleNext(D0, 480, dl);
  TEST_ASSERT_TRUE(p.withPhoto);
  TEST_ASSERT_FALSE(p.separatePhoto);
  TEST_ASSERT_TRUE(p.alignedReading);
  dl.next_photo_at = D0 + 26 * H + 1;
  TEST_ASSERT_FALSE(scheduleNext(D0, 480, dl).separatePhoto);
  dl.next_photo_at = D0 + 26 * H;
  TEST_ASSERT_TRUE(scheduleNext(D0, 480, dl).separatePhoto);   // 8 h: the photo at 24 h fits
}

void test_if_only_the_photo_comes_the_reading_counts_from_now(void) {
  // A loose interval from the DB (e.g. 600 min): no next_read_at; next_photo_at present.
  const Deadlines dl = { 0, D0 + 12 * H };
  Schedule p = scheduleNext(D0, 600, dl);
  TEST_ASSERT_EQUAL_UINT32(10 * H, p.waitS);
  TEST_ASSERT_FALSE(p.alignedReading);
  TEST_ASSERT_FALSE(p.withPhoto);   // the measurement (10 h) comes before the photo (12 h): no image
  TEST_ASSERT_TRUE(p.separatePhoto);
}

void test_interval_change_with_previous_deadlines(void) {
  // Switched from 8 h to 30 min: the stored deadlines (at 8 h and 12 h) exceed the 45 min bound
  // and are discarded; it counts 30 min from now and, being < 8 h, every reading carries a photo.
  const Deadlines old = { D0 + 8 * H, D0 + 12 * H };
  const Schedule p = scheduleNext(D0, 30, old);
  TEST_ASSERT_EQUAL_UINT32(1800, p.waitS);
  TEST_ASSERT_FALSE(p.alignedReading);
  TEST_ASSERT_TRUE(p.withPhoto);
  TEST_ASSERT_FALSE(p.separatePhoto);
  // From 30 min to 48 h: a 30 min deadline is still valid (within the new bound).
  const Deadlines shorted = { D0 + 1800, 0 };
  TEST_ASSERT_TRUE(scheduleNext(D0, 2880, shorted).alignedReading);
}

void test_invalid_interval_falls_back_to_30_minutes(void) {
  const Deadlines nothing = { 0, 0 };
  TEST_ASSERT_EQUAL_UINT32(1800, scheduleNext(D0, 0, nothing).waitS);
  TEST_ASSERT_EQUAL_UINT32(1800, scheduleNext(D0, 2881, nothing).waitS);
  TEST_ASSERT_EQUAL_UINT32(2880u * 60u, scheduleNext(D0, 2880, nothing).waitS);
}

void test_max_wait_fits_in_the_signed_millis_subtraction(void) {
  const Deadlines dl = { D0 + 72 * H, D0 + 26 * H };
  const Schedule p = scheduleNext(D0, 2880, dl);
  const uint32_t ms = p.waitS * 1000UL;
  TEST_ASSERT_TRUE(ms < 0x80000000u);
  // and with millis() about to wrap around, dueNow() = (int32_t)(millis()-next) >= 0
  const uint32_t nowMs = 0xFFFFFF00u;
  const uint32_t nextAt = nowMs + ms;
  TEST_ASSERT_TRUE((int32_t)(nowMs - nextAt) < 0);
  TEST_ASSERT_TRUE((int32_t)((nextAt) - nextAt) >= 0);
  TEST_ASSERT_TRUE((int32_t)((nextAt + 5) - nextAt) >= 0);
}

// ---------------------------------------------------------------------------
// Heartbeat
// ---------------------------------------------------------------------------
void test_heartbeat_without_session_does_not_go_out(void) {
  lat::State e; lat::restart(e);
  TEST_ASSERT_FALSE(lat::due(e, false, 0));
  TEST_ASSERT_FALSE(lat::due(e, false, 1000000));
}

void test_heartbeat_first_goes_out_as_soon_as_there_is_a_session_then_every_5_minutes(void) {
  lat::State e; lat::restart(e);
  TEST_ASSERT_TRUE(lat::due(e, true, 1000));
  lat::sent(e, 1000);
  TEST_ASSERT_FALSE(lat::due(e, true, 1000 + 299999));
  TEST_ASSERT_TRUE(lat::due(e, true, 1000 + 300000));
  lat::sent(e, 1000 + 300000);
  TEST_ASSERT_FALSE(lat::due(e, true, 1000 + 300000 + 1));
  TEST_ASSERT_TRUE(lat::due(e, true, 1000 + 600000));
}

void test_heartbeat_if_publish_fails_retries_on_the_next_pass(void) {
  lat::State e; lat::restart(e);
  TEST_ASSERT_TRUE(lat::due(e, true, 50));
  // without calling sent(): it is still due
  TEST_ASSERT_TRUE(lat::due(e, true, 70));
}

void test_heartbeat_after_reconnect_goes_out_soon_but_never_within_15_s(void) {
  lat::State e; lat::restart(e);
  lat::due(e, true, 1000);
  lat::sent(e, 1000);
  // The session drops and returns after 5 s: the server would discard a heartbeat sent within < 10 s, so it waits until 15 s.
  TEST_ASSERT_FALSE(lat::due(e, false, 3000));
  TEST_ASSERT_FALSE(lat::due(e, true, 6000));
  TEST_ASSERT_FALSE(lat::due(e, true, 1000 + 14999));
  TEST_ASSERT_TRUE(lat::due(e, true, 1000 + 15000));
  lat::sent(e, 1000 + 15000);
  // Another reconnection at 100 s: it goes out as soon as there is a session (first of the session), not at 300 s.
  TEST_ASSERT_FALSE(lat::due(e, false, 100000));
  TEST_ASSERT_TRUE(lat::due(e, true, 101000));
}

void test_heartbeat_not_blocked_by_a_long_reading(void) {
  // A reading blocks loop() for 90 s: the next pass already finds it overdue and sends it.
  lat::State e; lat::restart(e);
  lat::due(e, true, 0);
  lat::sent(e, 0);
  TEST_ASSERT_FALSE(lat::due(e, true, 250000));
  TEST_ASSERT_TRUE(lat::due(e, true, 340000));
}

void test_heartbeat_survives_millis_wraparound(void) {
  lat::State e; lat::restart(e);
  const uint32_t t0 = 0xFFFFFFFFu - 100000u;   // 100 s before millis() wraps around
  TEST_ASSERT_TRUE(lat::due(e, true, t0));
  lat::sent(e, t0);
  TEST_ASSERT_FALSE(lat::due(e, true, t0 + 299999u));        // overflows: 0xFFFFFFFF + ...
  TEST_ASSERT_TRUE(lat::due(e, true, t0 + 300000u));
  lat::sent(e, t0 + 300000u);
  TEST_ASSERT_FALSE(lat::due(e, true, t0 + 300000u + 1000u));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_interval_limit_is_2880_in_config_and_protocol);
  RUN_TEST(test_buffers_are_2_kb);
  RUN_TEST(test_without_time_counts_from_now_and_carries_a_photo);
  RUN_TEST(test_without_deadlines_behaves_as_before);
  RUN_TEST(test_6_hours_aligns_to_the_grid_and_all_carry_a_photo);
  RUN_TEST(test_6_hours_ignores_a_separate_photo_that_does_not_apply);
  RUN_TEST(test_8_hours_measurement_goes_without_photo_and_photo_at_12);
  RUN_TEST(test_24_hours_measurement_and_photo_coincide_and_are_a_single_reading_with_photo);
  RUN_TEST(test_48_hours_reading_at_48_and_daily_photo_in_between);
  RUN_TEST(test_reading_deadline_in_the_past_is_not_used_and_does_not_measure_now);
  RUN_TEST(test_reading_deadline_too_far_is_not_used);
  RUN_TEST(test_daylight_saving_change_day_fits_the_bound);
  RUN_TEST(test_unusable_photo_deadline_leaves_photo_in_all);
  RUN_TEST(test_if_only_the_photo_comes_the_reading_counts_from_now);
  RUN_TEST(test_interval_change_with_previous_deadlines);
  RUN_TEST(test_invalid_interval_falls_back_to_30_minutes);
  RUN_TEST(test_max_wait_fits_in_the_signed_millis_subtraction);
  RUN_TEST(test_heartbeat_without_session_does_not_go_out);
  RUN_TEST(test_heartbeat_first_goes_out_as_soon_as_there_is_a_session_then_every_5_minutes);
  RUN_TEST(test_heartbeat_if_publish_fails_retries_on_the_next_pass);
  RUN_TEST(test_heartbeat_after_reconnect_goes_out_soon_but_never_within_15_s);
  RUN_TEST(test_heartbeat_not_blocked_by_a_long_reading);
  RUN_TEST(test_heartbeat_survives_millis_wraparound);
  return UNITY_END();
}
