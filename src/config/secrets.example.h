// ===========================================================================
// secrets.example.h — TEMPLATE. This file DOES go into git.
//
// To use it:
//     cp src/config/secrets.example.h src/config/secrets.h
//     # then fill in your values in secrets.h
//
// `src/config/secrets.h` is in .gitignore and must NEVER be committed.
//
// secrets.h as a whole is optional (config.h compiles the same without it; see
// there for the defaults of API_BASE/MQTT_HOST/MQTT_PORT/BRAND_KEY). Only
// WIFI_SSID + DEVICE_TOKEN together enable the development shortcut that skips
// the configuration portal (net/portal.h, main.cpp:resolveCredentials());
// without them the node brings up its own WiFi portal so the user can
// configure it from a phone, with no cable.
//
// Every value below is a PLACEHOLDER: replace it with your own.
// ===========================================================================
#pragma once

// --- Network (optional: development shortcut, see above) ---
#define WIFI_SSID       "YOUR_WIFI_NETWORK"
#define WIFI_PASS       "YOUR_WIFI_PASSWORD"

// --- Backend ---
// API_BASE and MQTT_HOST are placeholders: set them to the address of YOUR
// own backend and broker. You can define them here or pass them as -D build
// flags.
#define API_BASE        "https://your-server.example.com"
// 8883 = TLS + mandatory authentication, the normal setup for a broker on a
// public server. In a development environment with a local Mosquitto with no
// TLS and no credentials, override it to 1883 in secrets.h (NOT here):
// net/mqtt_client.cpp chooses WiFiClient vs. WiFiClientSecure, and whether to
// send a user/password, by looking at this port at compile time.
#define MQTT_HOST       "your-server.example.com"
#define MQTT_PORT       8883
// MQTT_USER/MQTT_PASS: a broker on 8883 requires authentication. If they are
// missing, net/mqtt_client.cpp does NOT break the build: it simply does not
// try to connect to MQTT and warns once on the serial port (the rest of the
// node works the same: handshake/self-test/readings go over HTTPS, not MQTT).
// In a development secrets.h with MQTT_PORT 1883 they are not needed: that
// Mosquitto asks for no credentials, and removing them from here breaks
// nothing.
#define MQTT_USER       "YOUR_MQTT_USER"
#define MQTT_PASS       "YOUR_MQTT_PASSWORD"

// --- Identity ---
// DEVICE_ID is not defined here: it is derived from the chip ID at runtime, so
// the same binary serves the whole fleet.
//
// BRAND_KEY is THE credential of /hello: it must never hold a real value here
// or in any versioned file. Without secrets.h, config.h sets a deliberately
// invalid placeholder; see there for why.
#define BRAND_KEY       "YOUR_BRAND_KEY"       // brand key, shared by the whole fleet
// DEVICE_TOKEN (optional: development shortcut, see above). In a real
// deployment it is not defined here: it arrives by redeeming the pairing_code
// and is stored in NVS; see net/nvs_store.h and net/portal.h.
#define DEVICE_TOKEN    "dt_..."               // development only; in a real deployment it goes to NVS
