// ===========================================================================
// config.h — Node behavior constants
//
// The numbers you tune live here; pins live in pins_*.h. Nothing in this file
// is hardcoded elsewhere in the code: if a threshold shows up twice, sooner or
// later one of the two copies goes stale.
// ===========================================================================
#pragma once

#include <stdint.h>

// --- Firmware identity ---
// 0.2.0: full photometer (raw, unnormalized), strip brightness and photo
// profile controlled by the server, and the OTA client. From here on every
// future change is pushed over WiFi: this is the last flash over USB.
#define FW_VERSION                  "0.2.0"   // reported in /device/hello

// ---------------------------------------------------------------------------
// FACTORY network configuration (a "configuration portal without a cable"):
// secrets.h is no longer required to build. If it exists (development), its
// values win; if not (a fleet binary, with no cable involved), these factory
// values take its place so that `pio run -e classic-node` still builds.
//
// secrets.h is included HERE, before anything is set, so the #ifndef blocks
// below can see whether it arrived or not, regardless of the order in which
// each .cpp includes it again (all of them have #pragma once, so a second
// inclusion does nothing).
#if __has_include("config/secrets.h")
  #include "config/secrets.h"
#endif

// API_BASE, MQTT_HOST and MQTT_PORT are NOT credentials: they are the address
// of your backend/broker. The defaults below are PLACEHOLDERS
// ("your-server.example.com", not a real server). Before the node can talk to
// anything you must set them to your own server, either in secrets.h or with
// -D build flags (for example -DAPI_BASE=\"https://my-server.example.org\").
#ifndef API_BASE
#define API_BASE   "https://your-server.example.com"
#endif
#ifndef MQTT_HOST
#define MQTT_HOST  "your-server.example.com"
#endif
#ifndef MQTT_PORT
#define MQTT_PORT  8883
#endif

// BRAND_KEY IS a credential (the protocol authenticates with the brand_key in
// the request body), so it NEVER gets a real value here: that is exactly what
// secrets.h exists to avoid, a secret in a versioned file. This deliberately
// invalid placeholder only exists so that a build without secrets.h still
// compiles. A real fleet binary needs the real BRAND_KEY injected at build
// time (e.g. `-D BRAND_KEY=...` from a CI secret, never committed). Without
// it the node simply receives BRAND_INVALID on its first /hello and stops (the
// most harmless dead end: the key belongs to no one).
#ifndef BRAND_KEY
#define BRAND_KEY  "BRAND_KEY_NOT_CONFIGURED"
#endif

// --- Board selection ---
// The firmware is a single image for the whole fleet: what changes is the pin
// header, not the logic.
#include "config/pins_prod.h"

// --- Monitoring cycle ---
constexpr uint16_t READ_INTERVAL_MIN_DEFAULT = 30;   // the backend adjusts it
constexpr uint16_t READ_INTERVAL_MIN_MIN  = 1;
constexpr uint16_t READ_INTERVAL_MIN_MAX  = 2880;   // 48 h; protocol::cadence::INTERVAL_MIN_MAX is the same figure

// --- Canopy safety ---
// NOT optional: the worm-gear motor has plenty of torque to not notice that it
// has caught a branch, the plant or a hand.
constexpr uint32_t CANOPY_TIMEOUT_MS = 20000;

// --- Network ---
// Covers TCP connect + (if API_BASE is https://) the whole TLS handshake + the
// reading of the response. All three go through
// HTTPClient::setConnectTimeout()/setTimeout() in net/http_client.cpp, which
// forwards them as-is to the underlying WiFiClient/WiFiClientSecure. The old
// 15 s (the pre-TLS value) was already tight for plain HTTP alone; with TLS
// there are more round trips (ClientHello, certificate, ChangeCipherSpec...)
// before the POST can be sent, and the ping measured to this board lost 1 in
// 4 packets with up to 326 ms of latency: a single TCP retransmission at the
// wrong moment of the handshake already ate a good part of those 15 s. It is
// doubled to 30 s for real margin. (The ceiling of the mbedtls handshake
// itself, `handshake_timeout` in WiFiClientSecure, is left alone: the library
// sets it to 120 s by default, well above this, so there is no other number
// to keep in sync.)
constexpr uint32_t HTTP_TIMEOUT_MS  = 30000;
constexpr uint32_t MQTT_KEEPALIVE_S = 60;
// Reconnection backoff. The node lives for months outdoors and the network
// drops: retry without blocking loop() and without hammering the router.
constexpr uint32_t WIFI_BACKOFF_MS[] = { 1000, 2000, 5000, 15000, 30000 };
constexpr size_t   WIFI_BACKOFF_N    = sizeof(WIFI_BACKOFF_MS) / sizeof(WIFI_BACKOFF_MS[0]);

// Backoff the protocol requires for every "retryable" class (429/500/502/503/
// 504 and network failure/timeout on /api/device/*): 1, 2, 5, 15, 30, 60 s and
// then fixed at 60 s. Deliberately different from WIFI_BACKOFF_MS: that one is
// the link reconnection cadence, chosen by the firmware; this one is what the
// protocol demands so the backend is not hammered. The +-20% jitter is applied
// at the point of use (main.cpp), the same as in wifi_mgr.cpp.
constexpr uint32_t HTTP_BACKOFF_MS[] = { 1000, 2000, 5000, 15000, 30000, 60000 };
constexpr size_t   HTTP_BACKOFF_N    = sizeof(HTTP_BACKOFF_MS) / sizeof(HTTP_BACKOFF_MS[0]);

// Threshold of "could not talk to the server" before falling back to the
// portal (main.cpp, fallBackToPortalOnServerUnreachable()). ONLY while the node
// has never been linked, with the same criterion (and value) as
// wifi_mgr.cpp::NO_NETWORK_ATTEMPTS_LIMIT for networkNotFound(): 6 CONSECUTIVE
// /hello attempts without getting even one readable response from the backend
// (network failure or a body that does not parse), with the HTTP_BACKOFF_MS
// table between each one. This is not a "no Internet, give up": a node that
// has ALREADY been linked keeps retrying without limit. It only prevents
// someone setting the node up for the first time from staring at the
// "connecting" LED forever with no hint that, for instance, that WiFi network
// has no real Internet access (captive portal, broken DNS...).
constexpr size_t HANDSHAKE_NO_SERVER_LIMIT = 6;

// How long the LED stays in LedState::WIFI_REJECTED (flashing red,
// ui/led_state.h) before jumping to the portal when network::wrongPassword()
// returns true (main.cpp). Without this pause the LED would go from CONNECTING
// straight to the green of network::portal::run() (which paints NO_WIFI as
// soon as it starts) within a single loop() iteration, practically invisible
// to someone looking at the board from across the room: the warning has to be
// visible DURING those seconds, not just for an instant. 3 s at
// FAST_HALF_PERIOD_MS (150 ms, led_state.cpp) is about 10 blinks: plenty for
// the eye to register "the color changed", without becoming a noticeable wait
// for someone who already saw the warning and just wants the node to go back
// to the portal to fix the password.
constexpr uint32_t WRONG_PASSWORD_WARNING_MS = 3000;

// --- Soil moisture sensor calibration ---
// MEASURED with the sensor diagnostic, not invented. A span of 1839 counts:
// plenty of resolution. The scale is INVERTED: wetter = lower ADC reading, so
// DRY has to be greater than WET. Repeat if the probe or its wiring changes.
#if defined(BOARD_CLASSIC)
// Classic ESP32, probe on GPIO 14: measured on 2026-11-15 (32 samples, 11 dB).
constexpr int SOIL_ADC_DRY   = 2485;   // probe in air, dry
constexpr int SOIL_ADC_WET =  615;   // probe submerged up to the line
#else
constexpr int SOIL_ADC_DRY   = 2598;   // probe in air, dry
constexpr int SOIL_ADC_WET =  759;   // probe submerged up to the line
#endif

// The DHT11 caches internally: asking it for data faster than this returns the
// previous reading without re-reading the sensor.
constexpr uint32_t DHT_INTERVAL_MIN_MS = 2200;
constexpr int      DHT_RETRIES       = 3;

// --- Camera ---
constexpr uint16_t CAMERA_JPEG_QUALITY = 12;   // lower = better and heavier

// --- Protocol buffers ---
// readings without an image fit easily in 512; with an image it is sent separately.
constexpr size_t JSON_OUTPUT_BUFFER  = 1024;
// 2 KB (it used to be 512). /readings with everything plus next_read_at/
// next_photo_at measured 488 B of 511 and http_client silently TRUNCATED it;
// now there is 4x of margin. It costs 1.5 KB more per net::Response, which
// lives on the loop() stack (ARDUINO_LOOP_STACK_SIZE = 12 KB).
constexpr size_t JSON_INPUT_BUFFER = 2048;
// MQTT client buffer (PubSubClient::setBufferSize, on the heap): topic +
// header + payload. 2 KB (it used to be 512) so large commands (a ~1 KB
// ctl_cmd config) are not silently lost.
constexpr size_t BUFFER_MQTT = 2048;

// The result of the calibration sweep (24 cells) is around 1.2-1.4 KB, above
// JSON_OUTPUT_BUFFER (1 KB). Reusing that one as-is would make
// buildPhotometerSweepResult() return 0 ("did not fit") the first time anyone
// calibrated. Own STATIC buffer (see main.cpp): on the stack it overflowed
// loop()'s.
constexpr size_t JSON_PHOTOMETER_SWEEP_BUFFER = 2048;

// --- Camera photometer ---
// Time budget of the periodic measurement and of the one that accompanies a
// real `on` command (the latter is new: it used to have no ceiling). Two `on`
// commands in a row add up to 6 s at most, far below the backend's
// ACK_TIMEOUT_MS_DEFAULT=30000.
constexpr uint32_t VERIFICATION_MAX_TIME_MS       = 3000;
// With the lamp driven by infrared, verifying a `light on` includes
// LAMP_WAIT_AFTER_IR_MS between emitting and measuring "after", so its budget
// goes up from 3 to 8 s (measure before ~1 s + emit ~0.1 s + wait 2 s +
// measure after ~0.5 s + back to JPEG ~0.5 s = ~4-5 s). Two `on` commands in a
// row stay far below ACK_TIMEOUT_MS_DEFAULT=30000. NOT measured on the bench.
constexpr uint32_t ORDER_VERIFICATION_MAX_TIME_MS = 8000;
// How long to wait after emitting `ir.on` before the "after" measurement: the
// lamp does not react instantly (driver start-up, warm-up) and the remote gives
// no confirmation. If the real lamp takes longer, the camera will not see the
// light rise and the server will report the state as unknown
// (camara_no_vio_luz).
constexpr uint32_t LAMP_WAIT_AFTER_IR_MS = 2000;
constexpr uint32_t SWEEP_MAX_TIME_MS            = 8000;

// --- OTA ---
// TOTAL budget of the download, with its own wall clock independent of
// HTTP_TIMEOUT_MS (which is per block, not for the whole download). Without
// this, a download that keeps retransmitting on this lossy network (1 in 4
// packets lost, 326 ms of latency) could drag on for minutes with nothing to
// cut it off.
constexpr uint32_t OTA_MAX_TIME_MS = 240000;   // 4 min

// RENEWABLE confirmation window (restarted with every readable /hello) and
// ABSOLUTE ceiling that is never renewed. See net/ota_version.h for the full
// state machine and why both are needed.
constexpr uint32_t OTA_CONFIRM_DEADLINE_MS        = 180000;   //  3 min
constexpr uint32_t OTA_CONFIRM_DEADLINE_MAX_MS = 900000;   // 15 min

// NO hung-loop() watchdog, on purpose. Two were tried and both rolled back
// HEALTHY images:
//   - enableLoopWDT(): the loopTask TWDT is only fed once per iteration,
//     BEFORE loop() is called (cores/esp32/main.cpp), and it fires after 5 s
//     (CONFIG_ESP_TASK_WDT_TIMEOUT_S in the sdkconfig). A slow /hello trips it.
//   - an esp_timer of 40 s re-armed on every iteration: not enough either. A
//     single legitimate iteration can exceed that, because the TLS handshake is
//     not bounded by HTTP_TIMEOUT_MS: WiFiClientSecure leaves it at its
//     default 120 s (as the comment on HTTP_TIMEOUT_MS, above, says).
// And it is not needed: a truly hung loop() never confirms the image, so
// OTA_CONFIRM_DEADLINE_MAX_MS (an esp_timer that runs in its own task, not in
// loopTask) restarts it after 15 min and the bootloader rolls back. Rolling
// back a hung node after 15 min instead of 40 s is a small price; wrongly
// rolling back a good firmware every time the network is slow is not.

// --- Light brightness ---
// A brightness level the server can set for the light (it only has an effect
// on boards with a dimmable LED light; the classic node's lamp is driven by
// infrared). The node does NOT blindly trust what the server sends: even if a
// 255 arrived by mistake, it is clamped here. The upper ceiling is a software
// limit.
constexpr uint8_t LIGHT_BRIGHTNESS_MIN = 10;
constexpr uint8_t LIGHT_BRIGHTNESS_MAX = 100;
constexpr uint8_t LIGHT_BRIGHTNESS_DEFAULT = 60;
