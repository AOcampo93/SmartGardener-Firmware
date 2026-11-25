#include "sensors/calibration.h"

#include <math.h>

namespace sensors {

static float clamp(float v, float min, float max) {
  if (v < min) return min;
  if (v > max) return max;
  return v;
}

float normalizeHumidity(int raw, int adcDry, int adcWet) {
  // Impossible calibration: dry must read MORE than wet. Returning NAN is the
  // right thing — the backend will see it as "sensor absent" and will not make
  // watering decisions with a made-up number.
  if (adcDry <= adcWet) return NAN;

  const float travel = (float)(adcDry - adcWet);
  const float humidity   = (float)(adcDry - raw) * 100.0f / travel;
  return clamp(humidity, 0.0f, 100.0f);
}

float normalizeRelativeLight(int raw, int adcMax) {
  if (adcMax <= 0) return NAN;
  if (raw < 0)   return NAN;
  return clamp((float)raw * 100.0f / (float)adcMax, 0.0f, 100.0f);
}

// ---------------------------------------------------------------------------
// AN ALL-ZERO FRAME PASSES THE CHECKSUM
// ---------------------------------------------------------------------------
// The library returns NAN when the checksum fails, and that is enough for almost
// everything. But a frame of ZEROS sums to zero, so its checksum is valid: the
// library accepts it and delivers 0.0 °C with 0 %RH as if it were a measurement.
//
// This is not theoretical. It happened in production with a real plant: the
// node sent 0.7 °C and 0 %RH for two readings in a row, while the same sensor,
// on the same pin and with the same wire, gave 25.2 °C and 57 %RH in the
// bench diagnostic (30 out of 30 correct). So the sensor was perfectly fine and
// what failed was believing an empty frame.
//
// The DHT11 takes about a second to stabilize after receiving power, and until
// then it can emit zeros. This used to go unnoticed because the first reading
// arrived half an hour after boot; since the node runs its test right after
// pairing, we read exactly in that window.
//
// The frame is discarded by RANGE and not only for being "all zero": the DHT11
// datasheet declares 20-90 %RH and 0-50 °C. A humidity below 20 is not merely
// odd, it is something that sensor cannot measure, so seeing it means the frame
// is not a measurement. Discarding it returns NAN, which the backend already
// interprets as "no data" -- and an honest gap is worth a thousand times more
// than an invented zero, because with that zero the AI would decide it is
// freezing cold in a living room at 25 degrees.
static constexpr float DHT11_HR_MIN = 20.0f;
static constexpr float DHT11_HR_MAX = 90.0f;
static constexpr float DHT11_T_MIN  = 0.0f;
static constexpr float DHT11_T_MAX  = 50.0f;

bool plausibleFrame(float t, float h) {
  if (h < DHT11_HR_MIN || h > DHT11_HR_MAX) return false;
  if (t < DHT11_T_MIN  || t > DHT11_T_MAX)  return false;
  return true;
}

}  // namespace sensors
