// mqtt_credentials.cpp — see mqtt_credentials.h.
#include "net/mqtt_credentials.h"

namespace network {
namespace mqtt {

bool isCredentialsRejection(int pubSubState) {
  return pubSubState == PUBSUB_BAD_CREDENTIALS || pubSubState == PUBSUB_UNAUTHORIZED;
}

Credential choose(const Selector& s, bool hasOwn, bool hasShared, uint32_t now) {
  bool parked = s.ownRejected;
  if (parked && (uint32_t)(now - s.rejectedAt) >= OWN_RETRY_MS) parked = false;

  if (hasOwn && !parked) return Credential::OWN;
  if (hasShared) return Credential::SHARED;
  // Rejected and with no shared credential to fall back on: all that is left is
  // to keep using the own one (with the usual backoff), which the backend will
  // eventually sync.
  if (hasOwn) return Credential::OWN;
  return Credential::NONE;
}

void recordAttempt(Selector& s, Credential used, bool connected, int pubSubState, uint32_t now) {
  if (used != Credential::OWN) return;
  if (connected) {
    s.ownRejected = false;
  } else if (isCredentialsRejection(pubSubState)) {
    s.ownRejected = true;
    s.rejectedAt = now;
  }
}

void restart(Selector& s) {
  s.ownRejected = false;
  s.rejectedAt = 0;
}

}  // namespace mqtt
}  // namespace network
