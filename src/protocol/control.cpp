// ===========================================================================
// control.cpp — See control.h. Without Arduino.h: it compiles the same for the ESP32 and for the native tests.
// ===========================================================================
#include "protocol/control.h"

#include <ArduinoJson.h>
#include <math.h>
#include <string.h>

#include "arms/limits.h"
#include "arms/remote_logic.h"

namespace protocol {

// --- A single copy of the numbers the server also knows ----------------------------------------
// (the server's hardCeilingFor, LIGHT_PARAM_LIMITS, SOIL_MIN_SPAN and ADC_MAX.)
static_assert(arms::limits::PUMP_CEILING_S == 300, "the pump ceiling is the server's");
static_assert(arms::remote::WAIT_MIN_MS == 500 && arms::remote::WAIT_MAX_MS == 6000, "settle_ms 500-6000");
static_assert(arms::remote::PAUSE_MIN_MS == 100 && arms::remote::PAUSE_MAX_MS == 2000, "step_pause_ms 100-2000");
static_assert(arms::remote::REPETITIONS_MIN == 1 && arms::remote::REPETITIONS_MAX == 3, "ir_repeats 1-3");

// `ctl` plus four more. Only what the firmware implements is declared:
// heartbeat (every 5 min), interval_2880 (accepts next_interval_min up to 2880),
// next_read_at and next_photo_at (schedules with time() if the server sends them).
const char* const NODE_FEATURES[] = { "ctl", "heartbeat", "interval_2880", "next_read_at", "next_photo_at" };
const size_t      N_NODE_FEATURES = sizeof(NODE_FEATURES) / sizeof(NODE_FEATURES[0]);

const char* kindName(KindCtl k) {
  switch (k) {
    case KindCtl::SELFTEST:    return "selftest";
    case KindCtl::CONFIG:      return "config";
    case KindCtl::REBOOT:      return "reboot";
    case KindCtl::SENSOR_READ: return "sensor_read";
    default:                   return "";
  }
}

const char* reasonName(DiagReason m) {
  switch (m) {
    case DiagReason::NO_RESPONSE:  return "no_response";
    case DiagReason::DISCONNECTED: return "disconnected";
    case DiagReason::SHORT:        return "short";
    case DiagReason::OUT_OF_RANGE: return "out_of_range";
    case DiagReason::NO_EFFECT:    return "no_effect";
    case DiagReason::ERROR:        return "error";
    case DiagReason::UNVERIFIED:   return "unverified";
    default:                       return "";
  }
}

const char* stateName(SensorState e) {
  switch (e) {
    case SensorState::NO_RESPONSE:  return "no_response";
    case SensorState::DISCONNECTED: return "disconnected";
    case SensorState::OUT_OF_RANGE: return "out_of_range";
    default:                         return "ok";
  }
}

DiagReason stateReason(SensorState e) {
  switch (e) {
    case SensorState::NO_RESPONSE:  return DiagReason::NO_RESPONSE;
    case SensorState::DISCONNECTED: return DiagReason::DISCONNECTED;
    case SensorState::OUT_OF_RANGE: return DiagReason::OUT_OF_RANGE;
    default:                         return DiagReason::NONE;
  }
}

// ---------------------------------------------------------------------------
// Classification
// ---------------------------------------------------------------------------
SensorVerdict classifySoil(int raw) {
  // Stuck at the ADC ceiling: the input is floating (loose wire). Stuck at zero: shorted to ground.
  // In a READING the second case is counted as `out_of_range` (an ADC 0 is not a moisture value):
  // `short` only exists in the diagnostic, which also carries the raw value for fine-tuning.
  if (raw >= SOIL_RAW_DISCONNECTED) return { SensorState::DISCONNECTED, DiagReason::DISCONNECTED };
  if (raw <= SOIL_RAW_SHORT)        return { SensorState::OUT_OF_RANGE, DiagReason::SHORT };
  return { SensorState::OK, DiagReason::NONE };
}

SensorVerdict classifyAir(bool replied, bool credibleFrame) {
  if (!replied)    return { SensorState::NO_RESPONSE, DiagReason::NO_RESPONSE };
  if (!credibleFrame) return { SensorState::OUT_OF_RANGE, DiagReason::OUT_OF_RANGE };
  return { SensorState::OK, DiagReason::NONE };
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
NodeConfig factoryConfig() {
  const arms::remote::LampParams l = arms::remote::factoryLampParams();
  return { CONFIG_MAGIC, 0, 0, 0, 0, SOIL_FACTORY_DEFAULT, SOIL_FACTORY_DEFAULT,
           l.wait_ms, l.pause_ms, l.repetitions };
}

static bool ceilingOk(uint32_t configured, uint32_t compiled) {
  return configured == 0 || configured <= compiled;   // 0 = not configured
}

bool configValid(const NodeConfig& c) {
  if (c.magic != CONFIG_MAGIC) return false;
  if (c.version < 0) return false;
  if (!ceilingOk(c.max_light_s, arms::limits::LIGHT_CEILING_S)) return false;
  if (!ceilingOk(c.max_pump_s, arms::limits::PUMP_CEILING_S)) return false;
  if (!ceilingOk(c.max_fan_s, arms::limits::FAN_CEILING_S)) return false;
  const bool factory = c.soil_dry == SOIL_FACTORY_DEFAULT && c.soil_wet == SOIL_FACTORY_DEFAULT;
  if (!factory) {
    if (c.soil_dry < 0 || c.soil_dry > SOIL_ADC_MAX) return false;
    if (c.soil_wet < 0 || c.soil_wet > SOIL_ADC_MAX) return false;
    if (c.soil_dry - c.soil_wet < SOIL_MIN_SEPARATION) return false;
  }
  const arms::remote::LampParams l = { c.light_wait_ms, c.light_pause_ms, c.light_repetitions };
  return arms::remote::validLampParams(l);
}

namespace {

// An integer from `v` within [min, max]; false if it is not an integer (a float with decimals, a string...) or is out of range.
bool integerIn(JsonVariantConst v, int64_t min, int64_t max, int64_t& output) {
  if (!v.is<int64_t>()) return false;
  const int64_t x = v.as<int64_t>();
  if (x < min || x > max) return false;
  output = x;
  return true;
}

// The arms of the vocabulary. The node only has `light`, `fan` and `valve`: for the others it accepts the
// key (the server does not send it, but a `max_value` for an arm the node lacks has nothing to cap) and ignores it.
bool vocabularyArm(const char* k) {
  static const char* const ARMS[] = { "valve", "light", "fan", "heater", "doser", "canopy" };
  for (const char* b : ARMS) if (strcmp(k, b) == 0) return true;
  return false;
}

bool parseArm(const char* arm, JsonObjectConst params, NodeConfig& c) {
  const bool isLight = strcmp(arm, "light") == 0;
  const bool isPump = strcmp(arm, "valve") == 0;
  const bool isFan = strcmp(arm, "fan") == 0;
  if (!isLight && !isPump && !isFan) return true;   // arm without a driver on this node: nothing to apply
  for (JsonPairConst kv : params) {
    const char* key = kv.key().c_str();
    int64_t x = 0;
    if (strcmp(key, "max_value") == 0) {
      const uint32_t ceiling = arms::limits::compiledCeiling(arm);
      // Above the compiled ceiling the server is wrong (or the frame was tampered with): the whole
      // command is rejected instead of silently clamping.
      if (!integerIn(kv.value(), 1, (int64_t)ceiling, x)) return false;
      if (isLight)           c.max_light_s = (uint32_t)x;
      else if (isPump)    c.max_pump_s = (uint32_t)x;
      else                 c.max_fan_s = (uint32_t)x;
    } else if (isLight && strcmp(key, "settle_ms") == 0) {
      if (!integerIn(kv.value(), arms::remote::WAIT_MIN_MS, arms::remote::WAIT_MAX_MS, x)) return false;
      c.light_wait_ms = (uint32_t)x;
    } else if (isLight && strcmp(key, "step_pause_ms") == 0) {
      if (!integerIn(kv.value(), arms::remote::PAUSE_MIN_MS, arms::remote::PAUSE_MAX_MS, x)) return false;
      c.light_pause_ms = (uint32_t)x;
    } else if (isLight && strcmp(key, "ir_repeats") == 0) {
      if (!integerIn(kv.value(), arms::remote::REPETITIONS_MIN, arms::remote::REPETITIONS_MAX, x)) return false;
      c.light_repetitions = (uint32_t)x;
    } else {
      return false;   // a parameter the node does not know: no guessing
    }
  }
  return true;
}

bool parseConfig(JsonObjectConst doc, NodeConfig& c) {
  c = factoryConfig();
  int64_t x = 0;
  if (!integerIn(doc["config_version"], 0, CONFIG_VERSION_MAX, x)) return false;
  c.version = (int32_t)x;

  for (JsonPairConst kv : doc) {
    const char* k = kv.key().c_str();
    if (strcmp(k, "request_id") == 0 || strcmp(k, "kind") == 0 || strcmp(k, "config_version") == 0) continue;
    if (strcmp(k, "arms") == 0) {
      if (!kv.value().is<JsonObjectConst>()) return false;
      for (JsonPairConst a : kv.value().as<JsonObjectConst>()) {
        const char* arm = a.key().c_str();
        if (!vocabularyArm(arm)) return false;
        if (!a.value().is<JsonObjectConst>()) return false;
        if (!parseArm(arm, a.value().as<JsonObjectConst>(), c)) return false;
      }
    } else if (strcmp(k, "sensors") == 0) {
      if (!kv.value().is<JsonObjectConst>()) return false;
      for (JsonPairConst s : kv.value().as<JsonObjectConst>()) {
        // Today only the soil probe has an editable calibration.
        if (strcmp(s.key().c_str(), "soil_moisture") != 0) return false;
        if (!s.value().is<JsonObjectConst>()) return false;
        JsonObjectConst p = s.value().as<JsonObjectConst>();
        if (p.size() != 2) return false;   // `dry_adc` and `wet_adc`, together
        int64_t dry = 0, wet = 0;
        if (!integerIn(p["dry_adc"], 0, SOIL_ADC_MAX, dry)) return false;
        if (!integerIn(p["wet_adc"], 0, SOIL_ADC_MAX, wet)) return false;
        if (dry - wet < SOIL_MIN_SEPARATION) return false;
        c.soil_dry = (int32_t)dry;
        c.soil_wet = (int32_t)wet;
      }
    } else {
      return false;   // a top-level key the node does not know
    }
  }
  return configValid(c);
}

}  // namespace

Result parseCtlCommand(const char* json, size_t length, CtlCommand& output) {
  memset(&output, 0, sizeof(output));
  output.type = KindCtl::NONE;
  if (!json || length == 0) return Result::INVALID_JSON;
  // The largest `config` is ~350 B of payload; anything much bigger is not a command.
  if (length > 1024) return Result::STRING_TOO_LONG;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok) return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  if (doc["request_id"].isNull()) return Result::MISSING_FIELD;
  if (!doc["request_id"].is<const char*>()) return Result::WRONG_TYPE;
  const char* id = doc["request_id"].as<const char*>();
  if (strlen(id) >= MAX_REQUEST_ID) return Result::STRING_TOO_LONG;
  if (!isUuidV4(id)) return Result::VALUE_OUT_OF_RANGE;
  memcpy(output.request_id, id, 36);
  output.request_id[36] = '\0';

  if (doc["kind"].isNull()) return Result::MISSING_FIELD;
  if (!doc["kind"].is<const char*>()) return Result::WRONG_TYPE;
  const char* kind = doc["kind"].as<const char*>();
  KindCtl type = KindCtl::NONE;
  if (strcmp(kind, "selftest") == 0)         type = KindCtl::SELFTEST;
  else if (strcmp(kind, "config") == 0)      type = KindCtl::CONFIG;
  else if (strcmp(kind, "reboot") == 0)      type = KindCtl::REBOOT;
  else if (strcmp(kind, "sensor_read") == 0) type = KindCtl::SENSOR_READ;
  else return Result::NOT_SUPPORTED;   // the node does not guess; type stays NONE
  output.type = type;

  if (type == KindCtl::CONFIG) {
    NodeConfig c;
    if (!parseConfig(doc.as<JsonObjectConst>(), c)) {
      // All or nothing: whatever was half-read is not returned.
      output.config = factoryConfig();
      return Result::VALUE_OUT_OF_RANGE;
    }
    output.config = c;
  } else if (type == KindCtl::SENSOR_READ) {
    const char* s = doc["sensor"].is<const char*>() ? doc["sensor"].as<const char*>() : "";
    if (strlen(s) < sizeof(output.sensor)) strcpy(output.sensor, s);
  }
  return Result::OK;
}

// ---------------------------------------------------------------------------
// Builders
// ---------------------------------------------------------------------------
namespace {

size_t dump(const JsonDocument& doc, char* destination, size_t capacity) {
  const size_t written = serializeJson(doc, destination, capacity);
  if (written == 0 || written >= capacity) return 0;
  return written;
}

// The server rejects (422) whatever does not fit: it is not sent from here.
bool consistentElement(const DiagElement& e) {
  if (!e.type || e.type[0] == '\0') return false;
  if (e.reason == DiagReason::NONE || e.reason == DiagReason::UNVERIFIED) return e.ok;
  return !e.ok;   // a failure reason requires ok:false
}

bool putElements(JsonArray list, const DiagElement* items, size_t n) {
  for (size_t i = 0; i < n; i++) {
    const DiagElement& e = items[i];
    if (!consistentElement(e)) return false;
    JsonObject o = list.add<JsonObject>();
    o["type"] = e.type;
    o["ok"]   = e.ok;
    if (e.reason == DiagReason::NONE) o["reason"] = nullptr;
    else                                 o["reason"] = reasonName(e.reason);
    if (e.sample.n > 0) {
      if (e.sample.n > MAX_SAMPLE) return false;
      JsonObject m = o["sample"].to<JsonObject>();
      for (uint8_t j = 0; j < e.sample.n; j++) {
        if (!e.sample.key[j] || isnan(e.sample.value[j]) || isinf(e.sample.value[j])) continue;
        m[e.sample.key[j]] = e.sample.value[j];
      }
    }
  }
  return true;
}

void header(JsonDocument& doc, const char* device_id, const char* request_id, KindCtl kind, bool ok) {
  doc["device_id"]  = device_id;
  doc["request_id"] = request_id;
  doc["kind"]       = kindName(kind);
  doc["ok"]         = ok;
}

}  // namespace

size_t buildSelftestResult(char* destination, size_t capacity, const char* device_id,
                                  const char* request_id,
                                  const DiagElement* sensors, size_t nSensors,
                                  const DiagElement* arms, size_t nArms) {
  if (!destination || !device_id || !request_id) return 0;
  if (nSensors > 16 || nArms > 16 || nSensors + nArms == 0) return 0;
  JsonDocument doc;
  header(doc, device_id, request_id, KindCtl::SELFTEST, true);
  if (nSensors > 0 && !putElements(doc["sensors"].to<JsonArray>(), sensors, nSensors)) return 0;
  if (nArms > 0 && !putElements(doc["arms"].to<JsonArray>(), arms, nArms)) return 0;
  return dump(doc, destination, capacity);
}

size_t buildConfigResult(char* destination, size_t capacity, const char* device_id,
                                const char* request_id, int32_t config_version) {
  if (!destination || !device_id || !request_id || config_version < 0) return 0;
  JsonDocument doc;
  header(doc, device_id, request_id, KindCtl::CONFIG, true);
  doc["config_version"] = config_version;
  return dump(doc, destination, capacity);
}

size_t buildCtlResult(char* destination, size_t capacity, const char* device_id,
                             const char* request_id, KindCtl kind, const char* error) {
  if (!destination || !device_id || !request_id || kind == KindCtl::NONE) return 0;
  if (error && strcmp(error, "busy") != 0 && strcmp(error, "unsupported") != 0 &&
      strcmp(error, "invalid") != 0 && strcmp(error, "error") != 0)
    return 0;
  JsonDocument doc;
  header(doc, device_id, request_id, kind, error == nullptr);
  if (error) doc["error"] = error;
  return dump(doc, destination, capacity);
}

}  // namespace protocol
