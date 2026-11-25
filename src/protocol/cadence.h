// ===========================================================================
// cadence.h — When to take a measurement and when to take a photo.
//
// PURE logic (no Arduino.h, no millis(), no NVS): it receives "now" and the
// server's deadlines and returns how long to wait and whether the next reading
// carries a photo. This way it can be tested on the desktop (`pio test -e native`)
// and main.cpp only applies the result.
//
// In the /capabilities and /readings responses (only to nodes that declared the
// features) the server gives two instants as UTC epoch in SECONDS:
//   · next_read_at  — the next measurement, aligned to the clock (0, 6, 12 and 18 h...).
//   · next_photo_at — the next 12:00 local time; only with an interval >= 8 h.
// With them the node stops counting "since the last delivery" (which drifts by
// minutes per day and misaligns the weekly review) and schedules with time() (NTP).
//
// Epoch -> millis() conversion: main.cpp does it ONCE, at scheduling time:
// `nextAction = millis() + waitS * 1000`. No epoch is stored to compare later.
// A crystal clock drifts ~2 s per day and the next server response realigns
// everything, so nothing more is needed. Waits are clamped (see MAX_*) below
// 2^31 ms (24.8 days), which is what the signed subtraction in main.cpp::dueNow()
// tolerates.
// ===========================================================================
#pragma once

#include <stdint.h>

namespace protocol {
namespace cadence {

// Valid interval: what the node accepts in next_interval_min (the server contract is
// 5 min .. 48 h; the node accepts from 1 as a tolerance). Single copy here; config.h
// has READ_INTERVAL_MIN_MAX and main.cpp checks with static_assert that they match.
constexpr uint16_t INTERVAL_MIN_MIN = 1;
constexpr uint16_t INTERVAL_MIN_MAX = 2880;
bool intervalValid(int minutes);

// Same sanity threshold as net/ntp.cpp (2024-01-01T00:00:00Z): below it, "no time available".
constexpr uint32_t EPOCH_VALID_MIN = 1704067200;

// With an interval >= 8 h the server schedules a separate daily photo (next_photo_at) and the
// readings at next_read_at may go without an image. With a shorter interval, ALL readings carry a photo.
constexpr uint16_t NO_PHOTO_INTERVAL_MIN = 480;

// Two instants closer than this are considered the SAME one (with 24 h, next_read_at and
// next_photo_at coincide at 12:00): a single reading, with a photo.
constexpr uint32_t MATCH_TOLERANCE_S = 60;

// Sanity bounds for a received deadline. A strange clock (the node's or the server's) must
// not leave the node silent for days nor make it measure in a loop.
//  · next_read_at: at most 1.5 intervals ahead. The server's grid never exceeds 1 interval
//    (+-1 h on the day the clock changes), so 1.5 leaves margin without letting an absurd
//    deadline (another year) stall the node. For 2880 min that is 72 h.
//  · next_photo_at: the next 12:00, up to 24 h (+1 h for the clock change); clamped to 26 h,
//    NOT to a multiple of the interval: with 8 h the photo may be 24 h away.
//  · In the past (<= now): not used. The node does not measure "right now": an expired deadline
//    betrays an inconsistent clock, and measuring on every loop pass would hammer the server.
constexpr uint32_t MAX_PHOTO_S = 26u * 3600u;
// Maximum 1.5 intervals = 4320 min = 259200 s (3 days) = 2.6e8 ms, far below 2^31.
constexpr uint32_t MAX_WAIT_S = (uint32_t)INTERVAL_MIN_MAX * 60u * 3u / 2u;
static_assert(MAX_WAIT_S * 1000ull < 0x80000000ull, "the wait must fit in the signed subtraction of millis()");

// Server deadlines; 0 = absent.
struct Deadlines {
  uint32_t next_read_at;
  uint32_t next_photo_at;
};

struct Schedule {
  uint32_t waitS;           // how long to wait until the next reading
  bool     withPhoto;       // does that reading carry a photo?
  bool     alignedReading;  // true if waitS comes from next_read_at (or next_photo_at); false = counted from now
  bool     separatePhoto;   // true if a daily photo is scheduled separately (readings may go without an image)
};

// `now`: current UTC epoch, 0 if the clock is not set. `intervalMin`: the current interval
// (valid range 1..2880; out of range, 30 is used).
// Without a valid time, or without usable deadlines, it counts `intervalMin` from now and always
// carries a photo: this is the plain fixed-interval behavior.
Schedule scheduleNext(uint32_t now, uint16_t intervalMin, const Deadlines& deadlines);

// Is this deadline usable? true if it is in the future and no more than `maxS` seconds away.
bool usableDeadline(uint32_t deadline, uint32_t now, uint32_t maxS);

}  // namespace cadence

// ---------------------------------------------------------------------------
// Heartbeat: `{"device_id":..., "event":"heartbeat"}` every 5 min while an MQTT session is up.
// ---------------------------------------------------------------------------
namespace heartbeat {

constexpr uint32_t PERIOD_MS = 300000;    // the server's HEARTBEAT_INTERVAL_S = 300
// The server discards a heartbeat less than 10 s after the previous one; after a quick
// reconnection the first one waits at least this long (with margin) so it is not wasted.
constexpr uint32_t MIN_SEPARATION_MS = 15000;

struct State {
  bool     sentAny;         // a heartbeat has already been sent since boot
  uint32_t lastMs;          // millis() of the last one sent (valid if sentAny)
  bool     wasConnected;    // the MQTT session state on the previous loop pass
  bool     firstOfSession;  // one must be sent right after (re)connecting
};

void restart(State& e);
// Call on every loop pass with the session state and millis(). true = publish now. All with
// unsigned arithmetic: it survives the millis() rollover (49.7 days).
bool due(State& e, bool mqttSession, uint32_t nowMs);
// Call only when the publish succeeded; if it failed, `due` keeps returning true.
void sent(State& e, uint32_t nowMs);

}  // namespace heartbeat
}  // namespace protocol
