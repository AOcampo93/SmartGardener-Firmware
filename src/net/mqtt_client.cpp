// ===========================================================================
// mqtt_client.cpp — See mqtt_client.h.
//
// Library: PubSubClient (knolleary). It is preferred over alternatives such as
// arduino-mqtt or esp-idf's native MQTT client (esp_event + esp-mqtt) for two
// reasons:
//   1. Minimal footprint: few subscriptions and publications, no persistent
//      sessions — the "big" esp-mqtt client (with its own task and event queue)
//      would be more FreeRTOS than this need calls for.
//   2. It builds on Client& (WiFiClient/WiFiClientSecure), the same injection
//      pattern http_client.cpp already uses with HTTPClient — same style, a
//      single way of making TLS optional across the whole node.
// ===========================================================================
#include "net/mqtt_client.h"
#include "net/mqtt_credentials.h"

#include <Arduino.h>
#include <PubSubClient.h>
#include <string.h>

#include "config/config.h"
#if __has_include("config/secrets.h")
  #include "config/secrets.h"
#endif
#include "net/wifi_mgr.h"
#include "protocol/protocol.h"

// A production broker should require TLS and mandatory authentication on 8883
// (anonymous rejected, bad password rejected, good credentials connect); a
// development broker (a local Mosquitto) is 1883 with no TLS and no
// credentials. It is decided at compile time by MQTT_PORT (set in secrets.h or
// with -D), the same way http_client.cpp picks WiFiClientSecure when API_BASE
// is https://.
#if MQTT_PORT == 8883
  #define GARDENER_MQTT_TLS 1
  #include <WiFiClientSecure.h>
  #include "config/root_ca_mqtt.h"
#else
  #define GARDENER_MQTT_TLS 0
  #include <WiFiClient.h>
#endif
// MQTT_USER/MQTT_PASS are NO LONGER a compile-time #ifndef/#error: with
// secrets.h absent (the "configuration portal without a cable" — the same
// binary must build for the whole fleet) there is no way to have them as a
// macro. They are resolved at runtime (begin(), below) and, if they arrive
// empty, update() simply does not try to connect — see mqtt_client.h.

namespace network {
namespace mqtt {
namespace {

#if GARDENER_MQTT_TLS
WiFiClientSecure wifiClient;
#else
WiFiClient wifiClient;
#endif
PubSubClient client(wifiClient);

char deviceId_[protocol::MAX_DEVICE_ID];
char topicCmd_[64];
char topicAck_[64];
char topicPhotometerCmd_[64];
char topicPhotoCmd_[64];
char topicReadCmd_[64];
char topicOtaCmd_[64];
char topicOtaAck_[64];
char topicIrCmd_[64];
char topicCtlCmd_[64];
char topicEvent_[64];
OrderCallback callbackCmd_       = nullptr;
OrderCallback callbackPhotometer_ = nullptr;
OrderCallback callbackPhoto_      = nullptr;
OrderCallback callbackOta_       = nullptr;
OrderCallback callbackRead_      = nullptr;
OrderCallback callbackIr_        = nullptr;
OrderCallback callbackCtl_       = nullptr;

// Local copies of what was passed to begin(): setServer()/connect() need the
// buffer to stay alive beyond the call (same reason as wifi_mgr.cpp with
// ssid_/pass_).
char mqttHost_[64];
char mqttUser_[33];
char mqttPass_[65];
bool noCredentialsWarning_ = false;   // so the warning is not repeated on every iteration
char ownToken_[65];                // device_token: password of the OWN credential
Selector selector_;                   // own or shared on the next attempt
Credential lastUsed_ = Credential::NONE;

size_t   backoffIndex  = 0;
uint32_t nextAttempt = 0;

// Same backoff as wifi_mgr.cpp (WIFI_BACKOFF_MS + ±20% jitter, config.h): an
// MQTT session that drops is the same kind of link flakiness as a WiFi
// reconnection, not something the protocol asks to treat separately (that is
// HTTP_BACKOFF_MS, a different contract with the backend).
uint32_t backoffWithJitter(size_t index) {
  const size_t i = index < WIFI_BACKOFF_N ? index : WIFI_BACKOFF_N - 1;
  const uint32_t base = WIFI_BACKOFF_MS[i];
  return base * (uint32_t)random(80, 121) / 100;
}

void onReceive(char* topic, uint8_t* payload, unsigned int length) {
  // Several possible topics: each one dispatches to its own callback. A topic
  // that matches none of them is ignored — a defensive criterion.
  OrderCallback destination = nullptr;
  if      (strcmp(topic, topicCmd_) == 0)           destination = callbackCmd_;
  else if (strcmp(topic, topicPhotometerCmd_) == 0) destination = callbackPhotometer_;
  else if (strcmp(topic, topicPhotoCmd_) == 0)      destination = callbackPhoto_;
  else if (strcmp(topic, topicOtaCmd_) == 0)        destination = callbackOta_;
  else if (strcmp(topic, topicReadCmd_) == 0)       destination = callbackRead_;
  else if (strcmp(topic, topicIrCmd_) == 0)         destination = callbackIr_;
  else if (strcmp(topic, topicCtlCmd_) == 0)        destination = callbackCtl_;
  if (destination) destination((const char*)payload, (size_t)length);
}

bool connect() {
  // clientId = device_id: unique per node, so the broker does not kick out an
  // earlier session with the same id nor confuse two nodes with each other.
  //
  // With TLS (GARDENER_MQTT_TLS) the broker requires user/password on top of
  // TLS and rejects both anonymous and bad credentials. In development (1883)
  // the local broker still asks for nothing, so the usual 1-argument connect()
  // is sent: there is no point inventing credentials that Mosquitto does not
  // even check.
#if GARDENER_MQTT_TLS
  // First the OWN credential (user = device_id, password = device_token); if the
  // broker rejects it on credentials, the SHARED one from secrets.h/NVS
  // (transition). The fallback does not shorten the backoff.
  const bool hasOwn     = ownToken_[0] != '\0';
  const bool hasShared = mqttUser_[0] != '\0' && mqttPass_[0] != '\0';
  const uint32_t now = millis();
  const Credential chosen = choose(selector_, hasOwn, hasShared, now);
  if (chosen == Credential::NONE) return false;
  const bool ok = (chosen == Credential::OWN)
                      ? client.connect(deviceId_, deviceId_, ownToken_)
                      : client.connect(deviceId_, mqttUser_, mqttPass_);
  recordAttempt(selector_, chosen, ok, client.state(), now);
  if (!ok) {
    Serial.printf("[MQTT] connection rejected with the %s credential (state %d)\n",
                  chosen == Credential::OWN ? "own" : "shared", client.state());
    return false;
  }
  if (chosen != lastUsed_) {
    Serial.printf("[MQTT] connected with the %s credential\n", chosen == Credential::OWN ? "own" : "shared");
    lastUsed_ = chosen;
  }
#else
  if (!client.connect(deviceId_)) return false;
#endif
  // One subscribe() per topic. All but `cmd` use QoS 1 (the same criterion the
  // backend uses when publishing): a lost calibration, photo or update command
  // is not as cheap to retry on its own as `cmd`.
  client.subscribe(topicCmd_);
  client.subscribe(topicPhotometerCmd_, 1);
  client.subscribe(topicPhotoCmd_, 1);
  client.subscribe(topicOtaCmd_, 1);
  client.subscribe(topicReadCmd_, 1);   // "Read now"
  client.subscribe(topicIrCmd_, 1);     // learn a remote-control button
  client.subscribe(topicCtlCmd_, 1);    // control channel: selftest, config, reboot
  return true;
}

}  // namespace

void begin(const char* device_id, OrderCallback cmd, OrderCallback photometer,
            OrderCallback photo, OrderCallback ota, OrderCallback read,
            OrderCallback ir, OrderCallback ctl,
            const char* host, const char* user, const char* pass) {
  strncpy(deviceId_, device_id, sizeof(deviceId_) - 1);
  deviceId_[sizeof(deviceId_) - 1] = '\0';
  callbackCmd_        = cmd;
  callbackPhotometer_ = photometer;
  callbackPhoto_       = photo;
  callbackOta_        = ota;
  callbackRead_       = read;
  callbackIr_         = ir;
  callbackCtl_        = ctl;

  strncpy(mqttHost_, host ? host : "", sizeof(mqttHost_) - 1);
  mqttHost_[sizeof(mqttHost_) - 1] = '\0';
  strncpy(mqttUser_, user ? user : "", sizeof(mqttUser_) - 1);
  mqttUser_[sizeof(mqttUser_) - 1] = '\0';
  strncpy(mqttPass_, pass ? pass : "", sizeof(mqttPass_) - 1);
  mqttPass_[sizeof(mqttPass_) - 1] = '\0';

  protocol::topicCmd(topicCmd_, sizeof(topicCmd_), deviceId_);
  protocol::topicAck(topicAck_, sizeof(topicAck_), deviceId_);
  protocol::topicPhotometerCmd(topicPhotometerCmd_, sizeof(topicPhotometerCmd_), deviceId_);
  protocol::topicPhotoCmd(topicPhotoCmd_, sizeof(topicPhotoCmd_), deviceId_);
  protocol::topicReadCmd(topicReadCmd_, sizeof(topicReadCmd_), deviceId_);
  protocol::topicOtaCmd(topicOtaCmd_, sizeof(topicOtaCmd_), deviceId_);
  protocol::topicOtaAck(topicOtaAck_, sizeof(topicOtaAck_), deviceId_);
  protocol::topicIrCmd(topicIrCmd_, sizeof(topicIrCmd_), deviceId_);
  protocol::topicEvent(topicEvent_, sizeof(topicEvent_), deviceId_);
  protocol::topicCtlCmd(topicCtlCmd_, sizeof(topicCtlCmd_), deviceId_);

#if GARDENER_MQTT_TLS
  // setCACert(), NEVER setInsecure(): as in net/http_client.cpp with the
  // backend, without validating the broker's certificate against a trusted CA
  // anyone on the path could impersonate it and send commands to the
  // arm/pump just by speaking the MQTT protocol — exactly what TLS exists to
  // prevent. The CA (and why it is used) is documented in
  // config/root_ca_mqtt.h.
  wifiClient.setCACert(MQTT_CA_ROOT);
#endif

  client.setServer(mqttHost_, MQTT_PORT);
  // 2 KB (it used to be 512), on the heap. PubSubClient SILENTLY DROPS a packet
  // (incoming or outgoing) that does not fit; the command ceiling becomes ~2 KB
  // (a ctl_cmd config already reaches ~1 KB). setBufferSize reallocates and
  // returns false if there is no memory: it is reported in the log.
  if (!client.setBufferSize(BUFFER_MQTT)) {
    Serial.println("[MQTT] not enough memory for the 2 KB buffer; keeping the 256 B one.");
  }
  client.setKeepAlive((uint16_t)MQTT_KEEPALIVE_S);
  client.setCallback(onReceive);

  backoffIndex  = 0;
  nextAttempt = 0;   // first attempt as soon as there is WiFi, without waiting
}

void setOwnCredential(const char* device_token) {
  strncpy(ownToken_, device_token ? device_token : "", sizeof(ownToken_) - 1);
  ownToken_[sizeof(ownToken_) - 1] = '\0';
  restart(selector_);     // new token: the own credential is the first option again
  nextAttempt = 0;       // and it is tried right away, without waiting for the old credential's backoff
  backoffIndex  = 0;
}

bool connected() { return client.connected(); }

void update() {
  if (!network::connected()) return;   // with no link there is nothing to do here;
                                    // wifi_mgr is already reconnecting on its own

  if (client.connected()) {
    client.loop();   // dispatches incoming messages and sends the keepalive
    return;
  }

#if GARDENER_MQTT_TLS
  // A TLS broker requires authentication (it rejects both anonymous and a bad
  // password). Without credentials (see mqtt_client.h), hammering connect()
  // against the real broker knowing it will always fail would be worse than
  // waiting. Either the own credential (the device_token) or the shared one is
  // enough.
  if (ownToken_[0] == '\0' && (mqttUser_[0] == '\0' || mqttPass_[0] == '\0')) {
    if (!noCredentialsWarning_) {
      Serial.println("[MQTT] no device_token and no shared user/password; will not try to connect.");
      noCredentialsWarning_ = true;
    }
    return;
  }
#endif

  const uint32_t now = millis();
  if ((int32_t)(now - nextAttempt) < 0) return;   // not yet time

  if (connect()) {
    backoffIndex = 0;   // the next drop starts again at the short step
  } else {
    nextAttempt = now + backoffWithJitter(backoffIndex);
    if (backoffIndex < WIFI_BACKOFF_N - 1) backoffIndex++;
  }
}

void disconnect() {
  if (client.connected()) client.disconnect();   // calls Client::stop() internally
}

bool publishAck(const char* payload, size_t length) {
  if (!client.connected()) return false;
  return client.publish(topicAck_, (const uint8_t*)payload, (unsigned int)length, false);
}

bool publishOtaAck(const char* payload, size_t length) {
  if (!client.connected()) return false;
  return client.publish(topicOtaAck_, (const uint8_t*)payload, (unsigned int)length, false);
}

bool publishEvent(const char* payload, size_t length) {
  if (!client.connected()) return false;
  return client.publish(topicEvent_, (const uint8_t*)payload, (unsigned int)length, false);
}

}  // namespace mqtt
}  // namespace network
