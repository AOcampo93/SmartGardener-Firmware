// ===========================================================================
// ntp.cpp — See ntp.h.
// ===========================================================================
#include "net/ntp.h"

#include <Arduino.h>
#include <time.h>

namespace network {
namespace ntp {
namespace {

// Sanity threshold: any freshly booted ESP32 without an RTC reports an epoch
// close to 0 (1970), long before any real boot of the node. 1704067200 =
// 2024-01-01T00:00:00Z -- a date far enough back that the bound stays
// reasonable as years go by, without getting close to "today" (it avoids false
// negatives if pool.ntp.org itself returned a slightly stale time).
constexpr time_t EPOCH_SANITY = 1704067200;

// How often to retry configTime() while the clock is still unsynchronized. The
// first NTP packet can be lost without warning (UDP, no retransmission of its
// own); 5 s is a compromise between not staying silent for long after an
// unlucky boot and not hammering the pool of NTP servers with retries.
constexpr uint32_t RETRY_MS = 5000;

bool     started      = false;
uint32_t nextAttempt = 0;

void requestTime() {
  // Pure UTC: see ntp.h. Two well-known public NTP servers.
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
}

}  // namespace

void begin() {
  requestTime();
  started      = true;
  nextAttempt = millis() + RETRY_MS;
}

bool synced() {
  return time(nullptr) > EPOCH_SANITY;
}

void update() {
  if (!started || synced()) return;

  const uint32_t now = millis();
  if ((int32_t)(now - nextAttempt) < 0) return;   // not yet time

  requestTime();
  nextAttempt = now + RETRY_MS;
}

uint32_t epoch() {
  return synced() ? (uint32_t)time(nullptr) : 0;
}

}  // namespace ntp
}  // namespace network
