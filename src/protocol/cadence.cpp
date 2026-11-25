// ===========================================================================
// cadence.cpp — See cadence.h.
// ===========================================================================
#include "protocol/cadence.h"

namespace protocol {
namespace cadence {

bool intervalValid(int minutes) {
  return minutes >= INTERVAL_MIN_MIN && minutes <= INTERVAL_MIN_MAX;
}

bool usableDeadline(uint32_t deadline, uint32_t now, uint32_t maxS) {
  if (deadline == 0 || deadline <= now) return false;
  return (deadline - now) <= maxS;
}

Schedule scheduleNext(uint32_t now, uint16_t intervalMin, const Deadlines& deadlines) {
  if (!intervalValid(intervalMin)) intervalMin = 30;
  const uint32_t relativeS = (uint32_t)intervalMin * 60u;

  Schedule p;
  p.waitS = relativeS;
  p.withPhoto = true;
  p.alignedReading = false;
  p.separatePhoto = false;

  if (now < EPOCH_VALID_MIN) return p;   // no time: plain fixed interval

  // Bound for the reading: 1.5 intervals.
  const uint32_t maxReadingS = relativeS + relativeS / 2;
  const bool readingOk = usableDeadline(deadlines.next_read_at, now, maxReadingS);
  const uint32_t readingS = readingOk ? deadlines.next_read_at - now : relativeS;
  p.alignedReading = readingOk;
  p.waitS = readingS;

  // The separate photo only counts with a long interval: with a short one every reading carries a photo.
  const bool photoOk = intervalMin >= NO_PHOTO_INTERVAL_MIN &&
                      usableDeadline(deadlines.next_photo_at, now, MAX_PHOTO_S);
  if (!photoOk) return p;

  p.separatePhoto = true;
  const uint32_t photoS = deadlines.next_photo_at - now;
  if (photoS + MATCH_TOLERANCE_S < readingS) {
    // The photo comes before the measurement: wake up for it (with photo).
    p.waitS = photoS;
    p.withPhoto = true;
    p.alignedReading = true;
  } else if (photoS <= readingS + MATCH_TOLERANCE_S) {
    // They coincide (24 h: both at 12:00): a single reading, with photo.
    p.waitS = photoS < readingS ? photoS : readingS;
    p.withPhoto = true;
  } else {
    // The measurement comes before the daily photo: without an image.
    p.withPhoto = false;
  }
  return p;
}

}  // namespace cadence

namespace heartbeat {

void restart(State& e) {
  e.sentAny = false;
  e.lastMs = 0;
  e.wasConnected = false;
  e.firstOfSession = false;
}

bool due(State& e, bool mqttSession, uint32_t nowMs) {
  if (!mqttSession) {
    e.wasConnected = false;
    return false;
  }
  if (!e.wasConnected) {
    e.wasConnected = true;
    e.firstOfSession = true;   // new session: announce soon that the node is here
  }
  const uint32_t sinceLast = nowMs - e.lastMs;   // unsigned: still valid after the millis() rollover
  if (e.sentAny && sinceLast < MIN_SEPARATION_MS) return false;
  if (e.firstOfSession || !e.sentAny) return true;
  return sinceLast >= PERIOD_MS;
}

void sent(State& e, uint32_t nowMs) {
  e.sentAny = true;
  e.lastMs = nowMs;
  e.firstOfSession = false;
}

}  // namespace heartbeat
}  // namespace protocol
