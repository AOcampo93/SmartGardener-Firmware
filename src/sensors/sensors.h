// ===========================================================================
// sensors.h — The uniform sensor interface
//
// The contract: each sensor lives in its own .cpp and returns NAN when it is
// not present or the reading fails. NEVER a zero — a soil-moisture zero means
// "dry soil" and the AI would water; NAN means "I don't know" and travels as null.
//
// `readAll()` composes the Reading by calling each one. The rest of the
// firmware does not know whether behind readAirTemp() there is a DHT11 or an
// AHT20: changing the part means rewriting the inside of ONE file.
// ===========================================================================
#pragma once

#include <stdint.h>

#include "protocol/control.h"
#include "protocol/protocol.h"

namespace sensors {

// Initializes the hardware of all the sensors. Call once at boot.
void begin();

// --- One file per sensor ---
float readAirTemp();       // air.cpp          [DHT11 -> AHT20]
float readAirHumidity();    // air.cpp
float readSoilHumidity();   // soil_moisture.cpp [capacitive probe]
float readSoilTemp();      // soil_temp.cpp     [stub -> DS18B20]
float readLight();            // light.cpp         [camera photometer]
void  readNPK(float& n, float& p, float& k);  // npk.cpp [stub -> RS485]

// Composes the complete reading. `ts` is the UTC epoch of the moment of measuring.
protocol::Reading readAll(uint32_t ts);

// For the self-test: did the sensor respond in the last reading?
// This is what fills the `sensors[]` array of /device/capabilities.
bool airPresent();
bool soilPresent();

// --- State of each sensor, calibration and on-demand diagnostics ---------------------------------
// The state left by the LAST reading (`sensor_status`). Before the first
// reading it is not reliable: always query it after readAll().
protocol::SensorState airState();
protocol::SensorState soilState();

// The result of testing ONE sensor again (selftest). `a` and `b` are the measurement
// (DHT11: temperature and humidity; probe: moisture % and NAN) and `raw` is the probe's
// averaged ADC (-1 for the DHT11), which is what to look at to calibrate it.
struct DiagSensor {
  protocol::SensorState state;
  protocol::DiagReason   reason;
  float a;
  float b;
  int   raw;
};
// The DHT11 is genuinely read again (with its retries): it BLOCKS for up to ~7 s if it does not answer.
DiagSensor diagnoseAir();
// 32 averaged ADC samples (~2 ms).
DiagSensor diagnoseSoil();

// Soil probe calibration (`ctl_cmd config`). `SOIL_FACTORY_DEFAULT` (-1) in both
// = the config.h values. Inconsistent values (dry - wet < 200) are ignored and the factory values apply.
void setSoilCalibration(int32_t dry, int32_t wet);

}  // namespace sensors
