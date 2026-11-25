// ===========================================================================
// soil_moisture.cpp — Soil moisture with a capacitive probe.
//
// The driver only reads the ADC and delegates the conversion to
// normalizeHumidity(), which is pure logic and covered by native tests. This
// way the part most prone to mistakes —the inverted scale, the clamping, the
// impossible calibration— is verified without a board.
//
// Calibrated on the classic node: dry 2485, wet 615 (factory values; `ctl_cmd config` changes them).
// ===========================================================================
#include <Arduino.h>

#include "config/config.h"
#include "sensors/calibration.h"
#include "sensors/sensors.h"
#if defined(BOARD_CLASSIC)
#include <WiFi.h>
#include <esp_wifi.h>
#endif

namespace sensors {
namespace {

bool ready     = false;
bool replied = false;
protocol::SensorState state_ = protocol::SensorState::NO_RESPONSE;

// The calibration is a runtime setting (`ctl_cmd config`); the factory one comes from config.h.
int calibDry   = SOIL_ADC_DRY;
int calibWet = SOIL_ADC_WET;

// The ESP32's ADC has more than enough noise to make up a +-3 % moisture swing.
// 32 averaged samples cost less than 2 ms and keep it steady.
constexpr int SAMPLES = 32;

}  // namespace

void startSoil() {
  // 11 dB = full 0-3.3 V range. Without this the ADC saturates above 1.1 V and
  // the probe would always look wet.
  analogSetPinAttenuation(PIN_SOIL_MOISTURE, ADC_11db);
  analogReadResolution(12);   // 0-4095
  ready = true;
}

#if defined(BOARD_CLASSIC)
// On the classic ESP32 the probe is on GPIO 14, which is ADC2, and WiFi hogs
// ADC2 while it is on: analogRead() would return 0 and the probe would show up
// as "short-circuited". The radio is stopped only for the duration of the 32
// samples (under 2 ms), restarted, and we wait for it to reconnect before
// continuing, so that the upload of the reading that follows finds a network.
// With one reading every half hour, the interruption goes unnoticed. MQTT
// reconnects by itself in loop(), as after any WiFi drop.
constexpr uint32_t RECONNECT_WAIT_MS = 10000;
static int averageAdc() {
  const bool radio = (WiFi.getMode() != WIFI_OFF);
  const bool connectedBefore = radio && WiFi.status() == WL_CONNECTED;
  if (radio) esp_wifi_stop();
  uint32_t sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += analogRead(PIN_SOIL_MOISTURE);
    delayMicroseconds(50);
  }
  if (radio) {
    esp_wifi_start();
    if (connectedBefore) {
      WiFi.reconnect();
      const uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < RECONNECT_WAIT_MS) delay(50);
    }
  }
  return (int)(sum / SAMPLES);
}
#else
static int averageAdc() {
  uint32_t sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += analogRead(PIN_SOIL_MOISTURE);
    delayMicroseconds(50);
  }
  return (int)(sum / SAMPLES);
}
#endif

float readSoilHumidity() {
  if (!ready) { replied = false; state_ = protocol::SensorState::NO_RESPONSE; return NAN; }

  const int raw = averageAdc();

  // A raw value stuck at the absolute extremes of the ADC is not a measurement:
  // it is a disconnected probe (floating at 4095) or one shorted to ground (0).
  const protocol::SensorVerdict v = protocol::classifySoil(raw);
  state_ = v.state;
  if (v.state != protocol::SensorState::OK) { replied = false; return NAN; }

  replied = true;
  return normalizeHumidity(raw, calibDry, calibWet);
}

bool soilPresent() { return replied; }
protocol::SensorState soilState() { return state_; }

DiagSensor diagnoseSoil() {
  if (!ready) return { protocol::SensorState::NO_RESPONSE, protocol::DiagReason::NO_RESPONSE, NAN, NAN, -1 };
  const int raw = averageAdc();
  const protocol::SensorVerdict v = protocol::classifySoil(raw);
  const float humidity = v.state == protocol::SensorState::OK ? normalizeHumidity(raw, calibDry, calibWet) : NAN;
  return { v.state, v.reason, humidity, NAN, raw };
}

void setSoilCalibration(int32_t dry, int32_t wet) {
  if (dry == protocol::SOIL_FACTORY_DEFAULT || wet == protocol::SOIL_FACTORY_DEFAULT ||
      dry - wet < protocol::SOIL_MIN_SEPARATION) {
    calibDry = SOIL_ADC_DRY;
    calibWet = SOIL_ADC_WET;
    return;
  }
  calibDry = (int)dry;
  calibWet = (int)wet;
}

}  // namespace sensors
