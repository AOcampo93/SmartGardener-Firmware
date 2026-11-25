// ===========================================================================
// air.cpp — Air temperature and humidity.  [DHT11 -> AHT20 when the time comes]
//
// Bench-tested: 15 independent readings, 15 correct. The DHT11 holds up well on
// this board even though its protocol is bit-banged. The driver still retries,
// because WiFi and camera interrupts show up once the node starts doing real
// work, not on a test bench.
//
// Replacing it with an AHT20 means rewriting ONLY this file.
// ===========================================================================
#include <Arduino.h>
#include <DHT.h>

#include "sensors/calibration.h"
#include <math.h>

#include "config/config.h"
#include "sensors/sensors.h"

namespace sensors {
namespace {

DHT dht(PIN_DHT11, DHT11);

// The DHT11 caches for 2 s: asking faster returns the previous reading without
// re-reading anything. We keep the last good one and its instant so we do not
// fool ourselves into thinking we measured when we only re-read the cache.
float    lastTemp     = NAN;
float    lastHumidity  = NAN;
uint32_t lastReading  = 0;
bool     replied      = false;
// Why it did not answer (or that it did): what `sensor_status` and the selftest report.
protocol::SensorState state_ = protocol::SensorState::NO_RESPONSE;



void refresh() {
  const uint32_t now = millis();
  // Unsigned subtraction: correct even if millis() has rolled over (49.7 days).
  if (lastReading != 0 && (now - lastReading) < DHT_INTERVAL_MIN_MS) return;

  bool hadFrame = false;   // some frame arrived (even if not credible): `out_of_range`, not `no_response`
  for (int attempt = 0; attempt < DHT_RETRIES; attempt++) {
    const float t = dht.readTemperature();
    const float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) hadFrame = true;
    if (!isnan(t) && !isnan(h) && plausibleFrame(t, h)) {
      lastTemp    = t;
      lastHumidity = h;
      lastReading = now;
      replied     = true;
      state_       = protocol::SensorState::OK;
      return;
    }
    delay(DHT_INTERVAL_MIN_MS);   // without waiting, the retry reads the cache
  }

  // Retries exhausted: NAN, not the last good value. Serving old data as if it
  // were current is worse than admitting we do not know.
  lastTemp    = NAN;
  lastHumidity = NAN;
  lastReading = now;
  replied     = false;
  state_       = protocol::classifyAir(hadFrame, false).state;
}

}  // namespace

void startAir() { dht.begin(); }

float readAirTemp()    { refresh(); return lastTemp; }
float readAirHumidity() { refresh(); return lastHumidity; }
bool  airPresent()    { return replied; }
protocol::SensorState airState() { return state_; }

DiagSensor diagnoseAir() {
  lastReading = 0;   // 0 = "never": forces a real reading instead of serving the 2.2 s cache
  refresh();
  // refresh() already classified it: OK, `out_of_range` (an impossible frame arrived) or `no_response` (silence).
  return { state_, protocol::stateReason(state_), lastTemp, lastHumidity, -1 };
}

}  // namespace sensors
