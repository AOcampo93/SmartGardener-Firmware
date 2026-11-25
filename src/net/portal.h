// ===========================================================================
// portal.h — The configuration portal: how the node gets paired WITHOUT a cable.
//
// Without valid credentials in NVS (net/nvs_store.h), the node stops trying to
// talk to a router it does not know and instead brings up its own WiFi access
// point and serves a minimal page (HTML+CSS, no CDN, no dependencies) so the
// user, from a phone, can pick their network, type the password and paste the
// `pairing_code` the app gave them.
//
// It includes Arduino.h on purpose (WebServer/DNSServer/WiFi belong to the
// framework): it is not built in `pio test -e native`.
// ===========================================================================
#pragma once

namespace network {
namespace portal {

// Blocks the thread of execution until the user saves their configuration: it
// brings up the "Jardinero-XXXXXX" AP, serves the form, persists what the user
// types into NVS (net/nvs_store.h) and restarts the node with ESP.restart(). It
// NEVER returns to the caller -- by design ("on save, the node persists to NVS,
// restarts and boots already configured"). Call it only BEFORE initializing
// camera/sensors/MQTT/HTTP: that way the portal never coexists in memory with
// the HTTPS/MQTT TLS contexts.
void run(const char* device_id);

}  // namespace portal
}  // namespace network
