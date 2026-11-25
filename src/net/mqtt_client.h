// ===========================================================================
// mqtt_client.h — Commands over MQTT: subscribe to `cmd`, publish `ack`.
//
// It includes Arduino.h on purpose (PubSubClient belongs to the framework): it
// is not built in `pio test -e native`. It lives under `namespace network`, like
// wifi_mgr.h: it is another piece of "keep a link alive with reconnection and
// backoff", not a one-off POST like net::http_client — hence it depends on
// network::connected() instead of checking WiFi.status() on its own.
// ===========================================================================
#pragma once

#include <stddef.h>

namespace network {
namespace mqtt {

// Invoked ONCE for every message that arrives on its topic, synchronously
// inside update() — `payload` lives only during the call (it is the MQTT
// client's internal buffer) and is NOT '\0'-terminated: it is always used
// together with `length`, like protocol::parseOrder().
using OrderCallback = void (*)(const char* payload, size_t length);

// Sets the server, computes the topics for this device_id and registers the
// SEVEN callbacks: `cmd` is the arm command channel; photometer/photo/ota are
// the camera calibration, photo and firmware-update channels; `read` is
// read_cmd ("read now"); `ir` is ir_cmd (learn a remote-control button); `ctl`
// is ctl_cmd, the control channel. Call once in setup(), after computing the
// device_id. It does not connect yet — update() does that, like wifi_mgr, so
// setup() does not block waiting for the network.
//
// `host` is the factory default (config.h: MQTT_HOST, not secret -- it comes
// from secrets.h in development or from the placeholder default if there is no
// secrets.h). `user`/`pass` ARE credentials: if they arrive empty (""), the
// node has no other way to obtain them without secrets.h, and update() does not
// try to connect instead of hammering the broker with a connect() that would be
// rejected anyway.
void begin(const char* device_id, OrderCallback cmd, OrderCallback photometer,
             OrderCallback photo, OrderCallback ota, OrderCallback read,
             OrderCallback ir, OrderCallback ctl,
             const char* host, const char* user, const char* pass);

// Sets the node's OWN MQTT credential: user = device_id, password = its
// device_token (the HTTP one). It is the first one tried; if the broker rejects
// it, it falls back to the shared one (`user`/`pass` from begin()), without a
// fast loop (net/mqtt_credentials.h). Call after begin() and every time the
// token changes (pairing_code redemption). Empty token = no own credential.
void setOwnCredential(const char* device_token);

// Must be called on every loop() iteration, unconditionally: if there is WiFi
// (network::connected()) but no MQTT session, it reconnects with backoff
// (WIFI_BACKOFF_MS + jitter, config.h — same reason as wifi_mgr: it is link
// flakiness, not something the protocol requires to be handled like
// HTTP_BACKOFF_MS). If there is already a session, it dispatches pending
// messages and sends the keepalive. It never blocks for longer than
// PubSubClient::loop() itself.
void update();

bool connected();

// Closes the MQTT/TLS session if one is alive (PubSubClient::disconnect(),
// which in turn calls Client::stop() on the internal
// WiFiClient/WiFiClientSecure) and does nothing if there is none. ALWAYS call
// it before letting network::portal::run() bring up the portal from inside
// loop() (unlike entering the portal from setup(), which happens before
// begin() and therefore never has a session to close): the portal switches the
// WiFi mode to AP_STA and sets up its own WebServer/DNSServer, and leaving a
// TLS socket open from a session that will no longer be used is exactly the
// kind of leak that makes it harder to reason about the real free heap while
// the portal is active.
void disconnect();

// Publishes on jardinero/{device_id}/ack. Returns false if there is no MQTT
// session or if the broker rejected the publish (a packet larger than the
// buffer, for example).
bool publishAck(const char* payload, size_t length);

// Publishes on jardinero/{device_id}/ota_ack. It does NOT reuse publishAck():
// that one is hardcoded to the arms' `ack` topic, and `ota_ack` is a different
// topic.
bool publishOtaAck(const char* payload, size_t length);

// Publishes on jardinero/{device_id}/event: `arm_state` and `boot`. QoS 0
// (PubSubClient only publishes with QoS 0): if there is no session it returns
// false and the caller retries on the next iteration — the event is not lost
// while it stays pending in main.cpp.
bool publishEvent(const char* payload, size_t length);

}  // namespace mqtt
}  // namespace network
