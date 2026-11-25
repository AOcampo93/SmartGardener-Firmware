// ===========================================================================
// mqtt_credentials.h — Which MQTT credential the node uses on each attempt.
//
// PURE, no Arduino.h: the decision is tested in `pio test -e native`;
// net/mqtt_client.cpp only applies it.
//
// There are two possible credentials:
//   - OWN: user = device_id, password = its device_token (the same one used for
//     HTTP). The broker creates it when the backend sees the token (in the
//     /hello that issues it or in the first authenticated request). With it the
//     node can only read its own commands and publish its ack/event.
//   - SHARED: the MQTT_USER/MQTT_PASS from secrets.h/NVS that older nodes
//     carry. The broker LIMITS it to the topics of the clientid it announces,
//     and it is retired once all nodes have migrated.
//
// RULE: connect with the own credential first. If the broker REJECTS it on
// credentials (CONNACK 4 "bad user name or password" or 5 "not authorized"),
// during the transition it falls back to the shared one, if it exists. That
// jump does NOT shorten the backoff: each attempt, with either one, waits what
// mqtt_client.cpp dictates, so there is no fast loop against the broker. After
// OWN_RETRY_MS the own credential is tried again (the backend will have synced
// it, or the token will have been rotated).
// ===========================================================================
#pragma once

#include <stdint.h>

namespace network {
namespace mqtt {

enum class Credential : uint8_t { OWN, SHARED, NONE };

// How long the own credential is parked after a rejection before trying it again.
constexpr uint32_t OWN_RETRY_MS = 10UL * 60UL * 1000UL;

// PubSubClient::state() status codes that mean "the credentials are no good"
// (MQTT_CONNECT_BAD_CREDENTIALS / MQTT_CONNECT_UNAUTHORIZED). The others (-2 no
// TCP/TLS connection, 1-3 server, -1/-3/-4 link) do NOT switch credentials: it
// is not this one's fault.
constexpr int PUBSUB_BAD_CREDENTIALS = 4;
constexpr int PUBSUB_UNAUTHORIZED    = 5;

struct Selector {
  bool     ownRejected = false;
  uint32_t rejectedAt     = 0;   // millis() of the last rejection of the own credential
};

bool isCredentialsRejection(int pubSubState);

// The credential for the NEXT attempt. `now` is millis() (the subtraction is
// safe against the 49-day overflow).
Credential choose(const Selector& s, bool hasOwn, bool hasShared, uint32_t now);

// Records the result of an attempt. `pubSubState` is client.state() after the failure.
void recordAttempt(Selector& s, Credential used, bool connected, int pubSubState, uint32_t now);

// Resets the selector (e.g. the node receives a new token after a redemption).
void restart(Selector& s);

}  // namespace mqtt
}  // namespace network
