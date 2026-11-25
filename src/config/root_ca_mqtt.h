// ===========================================================================
// root_ca_mqtt.h — The CA that validates the TLS of your MQTT broker.
//
// The broker listens on a raw TCP port (8883) with TLS and mandatory
// authentication. Many setups sign that certificate with their own private
// CA instead of a public one, which is stricter: the node then trusts only
// the one issuer that can sign a certificate for this broker.
//
// HOW TO FILL IT: paste here, in PEM format, the root CA certificate of YOUR
// broker (the public certificate, never its private key). For example:
//
//   openssl x509 -in mqtt_ca.crt -outform PEM
//
// If your broker uses a public CA (for example Let's Encrypt), paste that
// root instead (see root_ca_isrg_x1.h).
//
// This is PUBLIC information, not a credential, so it lives outside
// secrets.h. MQTT_USER, MQTT_PASS and device_token are the secrets.
//
// net/mqtt_client.cpp uses it with WiFiClientSecure::setCACert(), NEVER with
// setInsecure(): without validating the broker certificate, anyone on the
// path could impersonate it and send orders to the pump.
//
// While this is empty, the TLS connection to the broker fails on purpose.
// ===========================================================================
#pragma once

static const char MQTT_CA_ROOT[] =
"-----BEGIN CERTIFICATE-----\n"
"PASTE_YOUR_BROKER_ROOT_CA_HERE\n"
"-----END CERTIFICATE-----\n";
