// ===========================================================================
// protocol.cpp — Implementation of the node's messages.
// Without Arduino.h: it compiles the same for the ESP32 and for the native tests.
// ===========================================================================
#include "protocol.h"
#include "arms/limits.h"
#include "protocol/cadence.h"
#include "protocol/control.h"

#include <ArduinoJson.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace protocol {

// ---------------------------------------------------------------------------
// Closed vocabulary of arms
//
// A single copy, in English, which is what the database and the self-test
// already use. Whoever writes these strings on the other side is an LLM: the
// closed list and the explicit rejection are the difference between a visible
// failure and a pump running for twelve hours. The action is validated AGAINST
// ITS ARM, not against a common bag: "valve"+"up" has both words in the
// vocabulary and yet is not an order that exists.
// ---------------------------------------------------------------------------
namespace {

constexpr size_t MAX_ACTIONS = 4;   // light: on | off | press | dim

struct ArmSupported {
  const char* arm;
  const char* actions[MAX_ACTIONS];   // nullptr fills the unused slots
};

const ArmSupported VOCABULARY[] = {
  { "valve",  { "open", nullptr, nullptr, nullptr } },
  { "light",  { "on",   "off",   "press",  "dim"   } },   // press and dim are the newer actions
  { "fan",    { "on",   "off",   nullptr,  nullptr } },
  { "heater", { "on",   "off",   nullptr,  nullptr } },
  { "doser",  { "dose", nullptr, nullptr,  nullptr } },
  { "canopy", { "up",   "down",  nullptr,  nullptr } },
};

// Units allowed for light. The kit carries an LDR that gives a relative level
// via ADC; storing two scales in the same column without telling them apart
// cannot be fixed retroactively.
const char* const LIGHT_UNITS[] = { "lux", "relative", "luma" };

bool lightUnitValid(const char* unit) {
  if (!unit) return false;
  for (const char* u : LIGHT_UNITS) {
    if (strcmp(unit, u) == 0) return true;
  }
  return false;
}

// Closed vocabulary of `kind` for photometer_cmd. Three values, no bare
// "sweep": the backend needs to tell the strong step from the weak one to know
// which half of the calibration this result answers.
const char* const PHOTOMETER_KINDS[] = { "sweep_fuerte", "sweep_debil", "medir_ahora" };

bool photometerKindValid(const char* kind) {
  if (!kind) return false;
  for (const char* k : PHOTOMETER_KINDS) {
    if (strcmp(kind, k) == 0) return true;
  }
  return false;
}

}  // namespace

static_assert(arms::limits::LIGHT_CEILING_S == (uint32_t)LIGHT_VALUE_MAX, "there must be a single light ceiling");
static_assert(arms::limits::GENERAL_CEILING_S == (uint32_t)VALUE_MAX, "there must be a single general ceiling");

bool orderSupported(const char* arm, const char* action) {
  if (!arm || !action) return false;
  for (const ArmSupported& b : VOCABULARY) {
    if (strcmp(arm, b.arm) != 0) continue;
    for (const char* a : b.actions) {
      if (a && strcmp(action, a) == 0) return true;
    }
    return false;   // known arm, but the action is not one of its own
  }
  return false;     // unknown arm
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

// Copies, rejecting whatever does not fit instead of truncating. Truncating a
// decision_id is worse than failing: the ACK would come back with an id the
// backend does not recognize and the order would stay marked as not executed forever.
static bool copyExact(char* destination, size_t capacity, const char* source) {
  if (!destination || capacity == 0 || !source) return false;
  const size_t n = strlen(source);
  if (n == 0 || n >= capacity) return false;
  memcpy(destination, source, n + 1);
  return true;
}

// Assigns a float to the document following the contract: NAN is serialized as
// `null`, never as the non-standard NaN token, which breaks every strict JSON
// parser and makes the backend answer 400 MALFORMED_JSON.
static void putFloat(JsonObject obj, const char* key, float v) {
  if (isnan(v)) obj[key] = nullptr;
  else          obj[key] = v;
}

static size_t dump(const JsonDocument& doc, char* destination, size_t capacity) {
  const size_t written = serializeJson(doc, destination, capacity);
  // serializeJson returns what it would have written; if it equaled the capacity,
  // there was no room for the final null and the JSON is truncated.
  if (written == 0 || written >= capacity) return 0;
  return written;
}

// Reads an optional integer from the body and validates it against [min, max].
// `absentValue` is what is returned if the key is absent.
static Result readOptionalInt(JsonDocument& doc, const char* key,
                                    int minValue, int maxValue, int absentValue,
                                    uint16_t& output) {
  if (doc[key].isNull()) {
    output = (uint16_t)absentValue;
    return Result::OK;
  }
  if (!doc[key].is<int>()) return Result::WRONG_TYPE;
  const int v = doc[key].as<int>();
  if (v < minValue || v > maxValue) return Result::VALUE_OUT_OF_RANGE;
  output = (uint16_t)v;
  return Result::OK;
}

// Optional UTC epoch in seconds (`next_read_at`, `next_photo_at`). Unlike
// next_interval_min it NEVER rejects the message: a malformed schedule field (text, negative,
// zero, with decimals) counts as "absent" and the node counts from the last delivery as before.
// Losing the light settings or an OTA because of a broken schedule field would cost more than
// a misaligned reading.
static uint32_t readOptionalEpoch(JsonDocument& doc, const char* key) {
  if (!doc[key].is<uint32_t>()) return 0;
  return doc[key].as<uint32_t>();
}

// Shared by the /hello (c)/(d) response and the /readings response: the same
// five settings the server pushes on every round, with the same factory
// default if they are missing. `expPresent`/`exposure`/`gain` MUST arrive
// already set to the sane default (false/0/0) before calling, just like
// `brightness`/`profile`/`fw`: this function only OVERWRITES them if the JSON
// carries something, and never leaves them half-set if it hits an error midway
// (the error `Result` makes the caller discard the whole message).
static Result readServerSettings(JsonDocument& doc,
                                     bool& expPresent, int& exposure, int& gain,
                                     uint8_t& brightness, PhotoProfile& profile,
                                     FirmwareUpdate& fw) {
  // light_exposure / light_gain — atomic: both or neither.
  const bool expMissing = doc["light_exposure"].isNull();
  const bool gainMissing = doc["light_gain"].isNull();
  if (expMissing != gainMissing) return Result::MISSING_FIELD;
  if (!expMissing) {
    if (!doc["light_exposure"].is<int>() || !doc["light_gain"].is<int>())
      return Result::WRONG_TYPE;
    const int e = doc["light_exposure"].as<int>();
    const int g = doc["light_gain"].as<int>();
    if (e < 10 || e > 800 || g < 0 || g > 30) return Result::VALUE_OUT_OF_RANGE;
    expPresent = true; exposure = e; gain = g;
  }

  // light_brightness — always present, 10-100.
  if (!doc["light_brightness"].isNull()) {
    if (!doc["light_brightness"].is<int>()) return Result::WRONG_TYPE;
    const int b = doc["light_brightness"].as<int>();
    if (b < 10 || b > 100) return Result::VALUE_OUT_OF_RANGE;
    brightness = (uint8_t)b;
  }

  // camera_profile — always present, with a default PER FIELD: a key missing
  // inside the object is not an error, it keeps the default `profile` already
  // carries (set by setDefaultPhotoProfile() before the call).
  if (!doc["camera_profile"].isNull()) {
    JsonVariantConst cp = doc["camera_profile"];
    if (!cp.is<JsonObjectConst>()) return Result::WRONG_TYPE;

    if (!cp["discard_frames"].isNull()) {
      if (!cp["discard_frames"].is<int>()) return Result::WRONG_TYPE;
      const int v = cp["discard_frames"].as<int>();
      if (v < 0 || v > 10) return Result::VALUE_OUT_OF_RANGE;
      profile.discard_frames = v;
    }
    if (!cp["wb_mode"].isNull()) {
      if (!cp["wb_mode"].is<int>()) return Result::WRONG_TYPE;
      const int v = cp["wb_mode"].as<int>();
      if (v < 0 || v > 4) return Result::VALUE_OUT_OF_RANGE;
      profile.wb_mode = v;
    }
    if (!cp["saturation"].isNull()) {
      if (!cp["saturation"].is<int>()) return Result::WRONG_TYPE;
      const int v = cp["saturation"].as<int>();
      if (v < -2 || v > 2) return Result::VALUE_OUT_OF_RANGE;
      profile.saturation = v;
    }
    if (!cp["jpeg_quality"].isNull()) {
      if (!cp["jpeg_quality"].is<int>()) return Result::WRONG_TYPE;
      const int v = cp["jpeg_quality"].as<int>();
      // <4 blows the 64 KB budget (camera_limits.h): it is rejected as
      // out of range, like the rest of the fields in this object.
      if (v < 4 || v > 63) return Result::VALUE_OUT_OF_RANGE;
      profile.jpeg_quality = v;
    }
    if (!cp["frame_size"].isNull()) {
      if (!cp["frame_size"].is<const char*>()) return Result::WRONG_TYPE;
      const char* fs = cp["frame_size"];
      if (strcmp(fs, "QVGA") != 0 && strcmp(fs, "VGA") != 0 && strcmp(fs, "SVGA") != 0)
        return Result::VALUE_OUT_OF_RANGE;
      if (!copyExact(profile.frame_size, MAX_FRAME_SIZE, fs))
        return Result::STRING_TOO_LONG;
    }
  }

  // firmware_update — null = no update pending.
  if (!doc["firmware_update"].isNull()) {
    JsonVariantConst upd = doc["firmware_update"];
    if (!upd.is<JsonObjectConst>()) return Result::WRONG_TYPE;
    if (!upd["version"].is<const char*>() || !upd["url"].is<const char*>() ||
        !upd["sha256"].is<const char*>())
      return Result::WRONG_TYPE;
    if (!copyExact(fw.version, MAX_FW_VERSION, upd["version"]) ||
        !copyExact(fw.url, MAX_FW_URL, upd["url"]) ||
        !copyExact(fw.sha256, MAX_SHA256_HEX, upd["sha256"]))
      return Result::STRING_TOO_LONG;
    fw.exists = true;
  }

  return Result::OK;
}

const char* name(Result r) {
  switch (r) {
    case Result::OK:                     return "ok";
    case Result::INVALID_JSON:          return "json_invalido";
    case Result::MISSING_FIELD:            return "falta_campo";
    case Result::WRONG_TYPE:        return "tipo_incorrecto";
    case Result::VALUE_OUT_OF_RANGE:   return "valor_fuera_de_rango";
    case Result::STRING_TOO_LONG: return "cadena_demasiado_larga";
    case Result::BUFFER_TOO_SMALL:    return "buffer_insuficiente";
    case Result::NOT_SUPPORTED:           return "no_soportado";
  }
  return "desconocido";
}

const char* resultAck(Result r) {
  // The ACK speaks the closed vocabulary of the contract, not the firmware's internal one.
  switch (r) {
    case Result::OK:           return "ok";
    case Result::NOT_SUPPORTED: return "unsupported";
    default:                      return "error";
  }
}

void initialize(Reading& l) {
  l.air_temp = l.air_humidity = NAN;
  l.soil_moisture = l.soil_temp = NAN;
  l.light_value = NAN;
  l.light_unit = nullptr;
  l.light_natural = l.light_artificial = NAN;
  l.light_raw_natural = l.light_raw_artificial = NAN;
  l.npk_n = l.npk_p = l.npk_k = NAN;
  l.ts_device = 0;
  l.reading_id[0] = '\0';
}

void setDefaultPhotoProfile(PhotoProfile& p) {
  p.discard_frames = 3;
  p.wb_mode = 0;
  p.saturation = 0;
  p.jpeg_quality = 12;
  // Plain strcpy, not copyExact(): "SVGA" always fits in MAX_FRAME_SIZE
  // (8) by construction, and this default cannot fail without leaving the whole
  // profile meaningless — there is no better "safe state" to return here.
  strcpy(p.frame_size, "SVGA");
}

bool setReadingId(Reading& l, const char* reading_id) {
  if (!copyExact(l.reading_id, MAX_READING_ID, reading_id)) {
    l.reading_id[0] = '\0';
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Building
// ---------------------------------------------------------------------------

size_t buildHello(char* destination, size_t capacity,
                      const char* device_id, const char* brand_key,
                      const char* fw_version, const char* pairing_code) {
  if (!destination || !device_id || !brand_key) return 0;
  JsonDocument doc;
  doc["device_id"]  = device_id;
  doc["brand_key"]  = brand_key;
  if (fw_version)   doc["fw_version"] = fw_version;
  // Only on the first boot; afterwards the token already lives in NVS.
  if (pairing_code) doc["pairing_code"] = pairing_code;
  return dump(doc, destination, capacity);
}

size_t buildCapabilities(char* destination, size_t capacity,
                             const char* device_id, const char* fw_version,
                             const SensorInfo* sensors, size_t nSensors,
                             const ArmInfo* arms, size_t nArms,
                             const char* const* features, size_t nFeatures) {
  if (!destination || !device_id) return 0;
  if (nFeatures > 16 || (nFeatures > 0 && !features)) return 0;
  for (size_t i = 0; i < nFeatures; i++) {
    const char* f = features[i];
    if (!f || f[0] == '\0' || strlen(f) > 32) return 0;
    for (const char* c = f; *c; c++) {
      if (!((*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9') || *c == '_')) return 0;
    }
  }

  // The light unit is mandatory, and the backend validates every reading
  // against what is declared here. Declaring it wrongly, or not at all, leaves
  // /readings answering 422 forever: better not to send the self-test than to
  // send an inconsistent one.
  for (size_t i = 0; i < nSensors; i++) {
    if (!sensors[i].type) return 0;
    if (strcmp(sensors[i].type, "light") == 0 &&
        !lightUnitValid(sensors[i].unit))
      return 0;
  }

  JsonDocument doc;
  doc["device_id"] = device_id;
  if (fw_version) doc["fw_version"] = fw_version;

  JsonArray s = doc["sensors"].to<JsonArray>();
  for (size_t i = 0; i < nSensors; i++) {
    JsonObject o = s.add<JsonObject>();
    o["type"]  = sensors[i].type;
    o["model"] = sensors[i].model;
    o["ok"]    = sensors[i].ok;
    // Ignored outside `light`: it is not sent so as not to suggest it matters.
    if (strcmp(sensors[i].type, "light") == 0) o["unit"] = sensors[i].unit;
  }

  JsonArray a = doc["arms"].to<JsonArray>();
  for (size_t i = 0; i < nArms; i++) {
    JsonObject o = a.add<JsonObject>();
    o["type"]    = arms[i].type;
    o["channel"] = arms[i].channel;
    o["ok"]      = arms[i].ok;
  }
  // What the node understands. It replaces the server's previous list, so it goes in EVERY
  // self-test.
  if (nFeatures > 0) {
    JsonArray f = doc["features"].to<JsonArray>();
    for (size_t i = 0; i < nFeatures; i++) f.add(features[i]);
  }
  return dump(doc, destination, capacity);
}

size_t buildReadings(char* destination, size_t capacity,
                         const char* device_id,
                         const Reading& reading, const char* image_b64,
                         bool light_on_during_capture,
                         const char* request_id,
                         const ExtrasReading* extras) {
  if (!destination || !device_id) return 0;
  // Without a reading_id the backend answers 400 MISSING_FIELD and, worse, a retry
  // would duplicate the row: idempotency relies entirely on this field.
  if (reading.reading_id[0] == '\0') return 0;
  // If light was measured, it must carry a valid unit.
  if (!isnan(reading.light_value) && !lightUnitValid(reading.light_unit))
    return 0;

  JsonDocument doc;
  doc["device_id"]  = device_id;
  doc["reading_id"] = reading.reading_id;
  // Only on "read now"; without it, the body is identical to the usual one.
  if (request_id && request_id[0] != '\0') doc["request_id"] = request_id;
  // The body NEVER carries plant_id: if it did, the backend would answer
  // 409 PLANT_ID_UNEXPECTED and write nothing.

  // `ts_device` is informational and is never rejected as absurd; a 0
  // means "I have no time" and travels as null, which the contract accepts.
  if (reading.ts_device == 0) doc["ts_device"] = nullptr;
  else                        doc["ts_device"] = reading.ts_device;

  JsonObject r = doc["reading"].to<JsonObject>();
  putFloat(r, "air_temp",      reading.air_temp);
  putFloat(r, "air_humidity",  reading.air_humidity);
  putFloat(r, "soil_moisture", reading.soil_moisture);
  putFloat(r, "soil_temp",     reading.soil_temp);
  putFloat(r, "light_value",   reading.light_value);
  // The key is always present, null if there is no light sensor.
  if (isnan(reading.light_value)) r["light_unit"] = nullptr;
  else                            r["light_unit"] = reading.light_unit;
  putFloat(r, "light_natural",    reading.light_natural);
  putFloat(r, "light_artificial", reading.light_artificial);
  // Raw camera-photometer values: the node NO LONGER NORMALIZES, so these two
  // are the only light figures a camera node really provides —
  // light_value/natural/artificial above stay null for it on purpose
  // (light.cpp never touches them).
  putFloat(r, "light_raw_natural",    reading.light_raw_natural);
  putFloat(r, "light_raw_artificial", reading.light_raw_artificial);
  putFloat(r, "npk_n",         reading.npk_n);
  putFloat(r, "npk_p",         reading.npk_p);
  putFloat(r, "npk_k",         reading.npk_k);

  // The reading NEVER depends on the image fitting.
  //
  // JsonString(..., /*isStatic=*/true) tells ArduinoJson NOT to duplicate the
  // string in its own pool: it only stores the pointer. Without this, a
  // `const char*` that is not a literal is copied in full (ArduinoJson v7,
  // Strings/Adapters/RamString.hpp) — with an image of ~30-90 KB that would be
  // as many extra KB of the ESP32's internal heap, exactly what we must avoid
  // (the image buffer lives in PSRAM and must remain the only place where it
  // lives). It is safe: the pointer only needs to stay alive during THIS call,
  // which serializes and finishes before returning to the caller.
  if (image_b64) doc["image_b64"] = JsonString(image_b64, true);
  else            doc["image_b64"] = nullptr;

  // Sibling of image_b64, not inside `reading`: it is not a sensor measurement,
  // it is data about the capture itself. ALWAYS present, never optional — the
  // backend/app need it so they do not "correct" with wb_mode/saturation a
  // greenish tint that is actually the light strip deliberately switched on by
  // a real order in progress.
  doc["light_on_during_capture"] = light_on_during_capture;

  // Siblings of `reading`: the configuration version the node has applied (0 = never
  // configured) and the state of each sensor, so the app can tell "broken sensor" from
  // "no sensor". A sensor the node does not have does not appear.
  if (extras) {
    if (extras->config_version >= 0) doc["config_version"] = extras->config_version;
    if (extras->states && extras->nStates > 0) {
      JsonObject st = doc["sensor_status"].to<JsonObject>();
      for (size_t i = 0; i < extras->nStates; i++) {
        if (!extras->states[i].type) return 0;
        st[extras->states[i].type] = stateName(extras->states[i].state);
      }
    }
  }

  return dump(doc, destination, capacity);
}

size_t buildAck(char* destination, size_t capacity,
                    const char* device_id, const char* decision_id,
                    bool executed, const char* result, uint32_t duration_ms) {
  if (!destination || !device_id || !decision_id || !result) return 0;
  JsonDocument doc;
  doc["device_id"]   = device_id;
  doc["decision_id"] = decision_id;   // the thread that stitches request and reply together
  doc["executed"]    = executed;
  doc["result"]      = result;
  doc["duration_ms"] = duration_ms;
  return dump(doc, destination, capacity);
}

size_t buildAckWithVerification(char* destination, size_t capacity,
    const char* device_id, const char* decision_id, bool executed,
    const char* result, uint32_t duration_ms, bool hadVerification,
    float lumaBefore, float lumaAfter, bool saturatedAfter) {
  if (!destination || !device_id || !decision_id || !result) return 0;
  JsonDocument doc;
  doc["device_id"]   = device_id;
  doc["decision_id"] = decision_id;
  doc["executed"]    = executed;
  doc["result"]      = result;
  doc["duration_ms"] = duration_ms;
  if (hadVerification) {
    JsonObject root = doc.as<JsonObject>();
    putFloat(root, "luma_before", lumaBefore);
    putFloat(root, "luma_after",  lumaAfter);
    doc["light_saturated_after"] = saturatedAfter;
  }
  return dump(doc, destination, capacity);
}

// Topics are indexed by device_id, not by plant_id: the node's identity, its
// credentials and its primary key in the database are the same thing.
size_t topicCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicAck(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/ack", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicPhotometerCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/photometer_cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicPhotoCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/photo_cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicReadCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/read_cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicOtaCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/ota_cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicOtaAck(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/ota_ack", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicIrCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/ir_cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicCtlCmd(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/ctl_cmd", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

size_t topicEvent(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id || device_id[0] == '\0') return 0;
  const int n = snprintf(destination, capacity, "jardinero/%s/event", device_id);
  return (n < 0 || (size_t)n >= capacity) ? 0 : (size_t)n;
}

// ---------------------------------------------------------------------------
// Photometer
// ---------------------------------------------------------------------------
Result parsePhotometerCommand(const char* json, size_t length,
                                  PhotometerCommand& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  for (const char* key : { "kind", "request_id" }) {
    if (doc[key].isNull()) return Result::MISSING_FIELD;
  }
  if (!doc["kind"].is<const char*>() || !doc["request_id"].is<const char*>())
    return Result::WRONG_TYPE;

  // The closed vocabulary is checked BEFORE copying, just like
  // orderSupported() in parseOrder(): an unknown kind guesses nothing.
  if (!photometerKindValid(doc["kind"])) return Result::NOT_SUPPORTED;

  if (!copyExact(output.kind, MAX_KIND, doc["kind"]) ||
      !copyExact(output.request_id, MAX_REQUEST_ID, doc["request_id"])) {
    memset(&output, 0, sizeof(output));
    return Result::STRING_TOO_LONG;
  }
  return Result::OK;
}

size_t buildPhotometerSweepResult(char* destination, size_t capacity,
    const char* kind, const char* deviceId, const char* requestId,
    const SweepCell* cells, size_t nCells) {
  if (!destination || !kind || !deviceId || !requestId || !cells) return 0;

  JsonDocument doc;
  doc["kind"]       = kind;
  doc["device_id"]  = deviceId;
  doc["request_id"] = requestId;
  JsonArray grid = doc["grid"].to<JsonArray>();
  for (size_t i = 0; i < nCells; i++) {
    JsonObject c = grid.add<JsonObject>();
    c["exposure"] = cells[i].exposure;
    c["gain"]     = cells[i].gain;
    putFloat(c, "avg", cells[i].avg);
    c["pct_saturado"] = cells[i].pct_saturated;
  }
  return dump(doc, destination, capacity);
}

size_t buildPhotometerMeasurementResult(char* destination, size_t capacity,
    const char* deviceId, const char* requestId,
    float rawNatural, float rawArtificial, bool valid) {
  if (!destination || !deviceId || !requestId) return 0;

  JsonDocument doc;
  doc["kind"]       = "medir_ahora";
  doc["device_id"]  = deviceId;
  doc["request_id"] = requestId;
  // putFloat() takes a JsonObject; doc.as<JsonObject>() is the same root seen
  // as an object (ArduinoJson v7), without copying anything.
  JsonObject root = doc.as<JsonObject>();
  putFloat(root, "raw_natural",    rawNatural);
  putFloat(root, "raw_artificial", rawArtificial);
  doc["valida"] = valid;
  return dump(doc, destination, capacity);
}

size_t buildDeviceError(char* destination, size_t capacity,
    const char* kind, const char* deviceId, const char* requestId,
    const char* error) {
  if (!destination || !deviceId || !requestId || !error) return 0;

  JsonDocument doc;
  if (kind) doc["kind"] = kind;
  doc["device_id"]  = deviceId;
  doc["request_id"] = requestId;
  doc["error"]      = error;
  return dump(doc, destination, capacity);
}

Result parsePhotometerResponse(const char* json, size_t length,
                                    PhotometerResponse& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  if (doc["ack"].isNull()) return Result::MISSING_FIELD;
  if (!doc["ack"].is<bool>()) return Result::WRONG_TYPE;
  output.ack = doc["ack"].as<bool>();

  // `status` is optional (medir_ahora does not carry it): it is not part of what
  // the node needs to decide anything, so an absent value does not fail.
  if (!doc["status"].isNull()) {
    if (!doc["status"].is<const char*>()) return Result::WRONG_TYPE;
    if (!copyExact(output.status, sizeof(output.status), doc["status"]))
      return Result::STRING_TOO_LONG;
  }
  return Result::OK;
}

// ---------------------------------------------------------------------------
// On-demand photo
// ---------------------------------------------------------------------------
Result parsePhotoCommand(const char* json, size_t length, PhotoCommand& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  if (doc["request_id"].isNull()) return Result::MISSING_FIELD;
  if (!doc["request_id"].is<const char*>()) return Result::WRONG_TYPE;
  if (!copyExact(output.request_id, MAX_REQUEST_ID, doc["request_id"])) {
    memset(&output, 0, sizeof(output));
    return Result::STRING_TOO_LONG;
  }
  return Result::OK;
}

bool isUuidV4(const char* t) {
  if (!t) return false;
  if (strlen(t) != 36) return false;
  for (int i = 0; i < 36; i++) {
    const char c = t[i];
    if (i == 8 || i == 13 || i == 18 || i == 23) {
      if (c != '-') return false;
    } else if (!isxdigit((unsigned char)c)) {
      return false;
    }
  }
  if (t[14] != '4') return false;
  const char v = t[19];
  return v == '8' || v == '9' || v == 'a' || v == 'b' || v == 'A' || v == 'B';
}

Result parseReadCommand(const char* json, size_t length, ReadCommand& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;
  // A valid order is ~60 B; something that nearly fills the MQTT buffer (512 B)
  // is not an order, so parsing is not even attempted.
  if (length > 256) return Result::STRING_TOO_LONG;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  if (doc["request_id"].isNull()) return Result::MISSING_FIELD;
  if (!doc["request_id"].is<const char*>()) return Result::WRONG_TYPE;
  const char* id = doc["request_id"].as<const char*>();
  if (strlen(id) >= MAX_REQUEST_ID) return Result::STRING_TOO_LONG;
  if (!isUuidV4(id)) return Result::VALUE_OUT_OF_RANGE;
  memcpy(output.request_id, id, 36);
  output.request_id[36] = '\0';
  return Result::OK;
}

size_t buildPhotoResult(char* destination, size_t capacity,
    const char* deviceId, const char* requestId,
    const char* imageB64, bool lightOnDuringCapture) {
  if (!destination || !deviceId || !requestId) return 0;

  JsonDocument doc;
  doc["device_id"]  = deviceId;
  doc["request_id"] = requestId;
  // Same reason as in buildReadings(): JsonString(..., true) prevents
  // ArduinoJson from duplicating a base64 string of up to ~87 KB in its own pool.
  if (imageB64) doc["image_b64"] = JsonString(imageB64, true);
  else           doc["image_b64"] = nullptr;
  doc["light_on_during_capture"] = lightOnDuringCapture;
  return dump(doc, destination, capacity);
}

// ---------------------------------------------------------------------------
// IR remote
// ---------------------------------------------------------------------------
Result parseIrCommand(const char* json, size_t length, IrCommand& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;
  if (length > 256) return Result::STRING_TOO_LONG;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  if (doc["kind"].isNull() || doc["request_id"].isNull()) return Result::MISSING_FIELD;
  if (!doc["kind"].is<const char*>() || !doc["request_id"].is<const char*>())
    return Result::WRONG_TYPE;
  if (strcmp(doc["kind"].as<const char*>(), "learn") != 0) return Result::NOT_SUPPORTED;
  if (!isUuidV4(doc["request_id"].as<const char*>())) return Result::VALUE_OUT_OF_RANGE;

  uint8_t timeout = IR_TIMEOUT_DEFAULT_S;
  if (!doc["timeout_s"].isNull()) {
    if (!doc["timeout_s"].is<int>()) return Result::WRONG_TYPE;
    const int t = doc["timeout_s"].as<int>();
    timeout = (t < (int)IR_TIMEOUT_MIN_S) ? IR_TIMEOUT_MIN_S
            : (t > (int)IR_TIMEOUT_MAX_S) ? IR_TIMEOUT_MAX_S
            : (uint8_t)t;
  }

  strcpy(output.kind, "learn");
  memcpy(output.request_id, doc["request_id"].as<const char*>(), 36);
  output.request_id[36] = '\0';
  output.timeout_s = timeout;
  return Result::OK;
}

size_t buildIrOkResult(char* destination, size_t capacity,
                              const char* device_id, const char* request_id,
                              const char* protocol, uint64_t code, uint16_t bits) {
  if (!destination || !device_id || !request_id || !protocol) return 0;
  if (!irCodeValid(protocol, code, bits)) return 0;
  char hex[MAX_HEX_IR];
  if (formatIrHex(code, hex, sizeof(hex)) == 0) return 0;

  JsonDocument doc;
  doc["device_id"]  = device_id;
  doc["request_id"] = request_id;
  doc["ok"]         = true;
  doc["protocol"]   = protocol;
  doc["code"]       = hex;
  doc["bits"]       = bits;
  return dump(doc, destination, capacity);
}

size_t buildIrErrorResult(char* destination, size_t capacity,
                                 const char* device_id, const char* request_id,
                                 const char* error) {
  if (!destination || !device_id || !request_id || !error) return 0;
  if (strcmp(error, "timeout") != 0 && strcmp(error, "unsupported") != 0 &&
      strcmp(error, "receiver_error") != 0)
    return 0;

  JsonDocument doc;
  doc["device_id"]  = device_id;
  doc["request_id"] = request_id;
  doc["ok"]         = false;
  doc["error"]      = error;
  return dump(doc, destination, capacity);
}

// ---------------------------------------------------------------------------
// Node events
// ---------------------------------------------------------------------------
size_t buildArmStateEvent(char* destination, size_t capacity, const char* device_id,
                               const char* state, uint32_t since, uint32_t until) {
  if (!destination || !device_id || !state) return 0;
  const bool on = strcmp(state, "on") == 0;
  if (!on && strcmp(state, "off") != 0 && strcmp(state, "unknown") != 0) return 0;

  JsonDocument doc;
  doc["device_id"] = device_id;
  doc["event"]     = "arm_state";
  doc["arm"]       = "light";
  doc["state"]     = state;
  if (since != 0)           doc["since"] = since;
  if (on && until != 0)     doc["until"] = until;
  return dump(doc, destination, capacity);
}

static bool validBootReason(const char* r) {
  if (!r || r[0] == '\0') return false;
  const size_t n = strlen(r);
  if (n > 40) return false;
  for (size_t i = 0; i < n; i++) {
    const char c = r[i];
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                    (c >= '0' && c <= '9') || c == '_' || c == '.' || c == ':' || c == '-';
    if (!ok) return false;
  }
  return true;
}

size_t buildBootEvent(char* destination, size_t capacity, const char* device_id,
                           const char* reason) {
  if (!destination || !device_id) return 0;
  JsonDocument doc;
  doc["device_id"] = device_id;
  doc["event"]     = "boot";
  if (validBootReason(reason)) doc["reason"] = reason;
  return dump(doc, destination, capacity);
}

size_t buildHeartbeatEvent(char* destination, size_t capacity, const char* device_id) {
  if (!destination || !device_id) return 0;
  // Only device_id and event: the server ignores any `features` in the heartbeat;
  // the features travel in /capabilities.
  JsonDocument doc;
  doc["device_id"] = device_id;
  doc["event"]     = "heartbeat";
  return dump(doc, destination, capacity);
}

// ---------------------------------------------------------------------------
// OTA
// ---------------------------------------------------------------------------
Result parseOtaCommand(const char* json, size_t length, OtaCommand& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  for (const char* key : { "version", "url", "sha256" }) {
    if (doc[key].isNull()) return Result::MISSING_FIELD;
    if (!doc[key].is<const char*>()) return Result::WRONG_TYPE;
  }

  const char* version = doc["version"];
  const char* url      = doc["url"];
  const char* sha256    = doc["sha256"];

  // An empty version has nothing meaningful to compare against (compareVersion()
  // would read it as 0.0.0, which would "look" always older: better to reject it
  // here, explicitly, than to let that accident decide on its own).
  if (version[0] == '\0') return Result::VALUE_OUT_OF_RANGE;

  // A binary that is going to be flashed is never downloaded in clear: without
  // "https://" it is rejected before attempting anything (same criterion as
  // http_client.cpp, which chooses WiFiClient vs. WiFiClientSecure by looking
  // at this same prefix).
  if (strncmp(url, "https://", 8) != 0) return Result::VALUE_OUT_OF_RANGE;

  // SHA-256 in hexadecimal: exactly 64 characters, not one more nor one
  // less — any other length is already a hash that cannot be valid, and
  // detecting it here avoids a half-baked comparison later.
  if (strlen(sha256) != 64) return Result::VALUE_OUT_OF_RANGE;

  if (!copyExact(output.version, MAX_FW_VERSION, version) ||
      !copyExact(output.url, MAX_FW_URL, url) ||
      !copyExact(output.sha256, MAX_SHA256_HEX, sha256)) {
    memset(&output, 0, sizeof(output));
    return Result::STRING_TOO_LONG;
  }
  return Result::OK;
}

size_t buildOtaAck(char* destination, size_t capacity, const char* deviceId,
    const char* version, const char* result) {
  if (!destination || !deviceId || !version || !result) return 0;

  JsonDocument doc;
  doc["device_id"] = deviceId;
  doc["version"]   = version;
  doc["result"]    = result;
  return dump(doc, destination, capacity);
}

// ---------------------------------------------------------------------------
// Parsing
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Extras of the `light` order: `ir`, `button`, `direction`, `steps`
// ---------------------------------------------------------------------------

// Reads a button from `ir`. Absent -> present=false and OK (whoever needs that
// button demands it later). Present but malformed -> error: a made-up code or
// one with a protocol outside the closed list is NOT emitted.
static Result readIrCode(JsonVariantConst v, IrCode& output) {
  memset(&output, 0, sizeof(output));
  if (v.isNull()) return Result::OK;
  if (!v.is<JsonObjectConst>()) return Result::WRONG_TYPE;

  for (const char* key : { "protocol", "code", "bits" }) {
    if (v[key].isNull()) return Result::MISSING_FIELD;
  }
  if (!v["protocol"].is<const char*>() || !v["code"].is<const char*>() ||
      !v["bits"].is<int>())
    return Result::WRONG_TYPE;

  const char* protocol = v["protocol"].as<const char*>();
  const int   bits      = v["bits"].as<int>();
  uint64_t    code      = 0;
  if (bits < 1 || bits > 64 || !parseIrHex(v["code"].as<const char*>(), code) ||
      !irCodeValid(protocol, code, (uint16_t)bits) ||
      strlen(protocol) >= MAX_IR_PROTOCOL)
    return Result::VALUE_OUT_OF_RANGE;

  strcpy(output.protocol, protocol);
  output.code     = code;
  output.bits     = (uint16_t)bits;
  output.present = true;
  return Result::OK;
}

// Everything in `light` that is not arm/action/value. Errors end up as ACK
// "error" (resultAck), which is what the contract asks for a `dim` out of
// range or a missing code: the node invents nothing.
static Result readLightExtras(JsonDocument& doc, Order& output) {
  JsonVariantConst ir = doc["ir"];
  if (!ir.isNull() && !ir.is<JsonObjectConst>()) return Result::WRONG_TYPE;

  Result r = readIrCode(ir["on"], output.ir_on);
  if (r != Result::OK) return r;
  r = readIrCode(ir["off"], output.ir_off);
  if (r != Result::OK) return r;
  r = readIrCode(ir["press"], output.ir_press);
  if (r != Result::OK) return r;
  r = readIrCode(ir["step"], output.ir_step);
  if (r != Result::OK) return r;

  // `button` is informational only: if it does not fit, it stays empty (the code
  // already comes in ir.press, there is no need to reject the order over a long name).
  if (doc["button"].is<const char*>()) {
    const char* b = doc["button"].as<const char*>();
    if (strlen(b) < MAX_BUTTON) strcpy(output.button, b);
  }

  const char* action = output.action;
  if (strcmp(action, "on") == 0) {
    if (!output.ir_on.present) return Result::MISSING_FIELD;
    // With a timer the `off` code is needed so the light switches itself off.
    if (output.value > 0.0f && !output.ir_off.present) return Result::MISSING_FIELD;
  } else if (strcmp(action, "off") == 0) {
    if (!output.ir_off.present) return Result::MISSING_FIELD;
  } else if (strcmp(action, "press") == 0) {
    if (!output.ir_press.present) return Result::MISSING_FIELD;
  } else if (strcmp(action, "dim") == 0) {
    if (doc["direction"].isNull() || doc["steps"].isNull()) return Result::MISSING_FIELD;
    if (!doc["direction"].is<const char*>()) return Result::WRONG_TYPE;
    if (!doc["steps"].is<int>()) return Result::WRONG_TYPE;
    const char* dir = doc["direction"].as<const char*>();
    const int   steps = doc["steps"].as<int>();
    if (strcmp(dir, "up") == 0)        output.direction = 1;
    else if (strcmp(dir, "down") == 0) output.direction = -1;
    else return Result::VALUE_OUT_OF_RANGE;
    if (steps < 1 || steps > (int)LIGHT_MAX_STEPS) return Result::VALUE_OUT_OF_RANGE;
    output.steps = (uint8_t)steps;
    if (!output.ir_step.present) return Result::MISSING_FIELD;
  }
  return Result::OK;
}

Result parseOrder(const char* json, size_t length, Order& output) {
  // Safe state from the start: if something fails and the caller ignores the
  // return value, it will not drive an arm with uninitialized memory.
  memset(&output, 0, sizeof(output));

  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  // --- Required fields ---
  for (const char* key : { "arm", "action", "value", "decision_id" }) {
    if (doc[key].isNull()) return Result::MISSING_FIELD;
  }

  // --- Types ---
  // is<const char*>() is false if the JSON carries a number where a string belongs.
  if (!doc["arm"].is<const char*>() ||
      !doc["action"].is<const char*>() ||
      !doc["decision_id"].is<const char*>())
    return Result::WRONG_TYPE;
  // And false if `value` arrives as "25" instead of 25.
  if (!doc["value"].is<float>()) return Result::WRONG_TYPE;

  // --- Closed vocabulary ---
  // Before the range: if the arm does not exist, `value` means nothing, and
  // "unsupported" tells the backend much more than "error". It runs on the JSON
  // before copying anything: a string that does not fit in the buffer is not in
  // the list either, so it is never compared against unterminated memory.
  if (!orderSupported(doc["arm"], doc["action"])) {
    memset(&output, 0, sizeof(output));
    return Result::NOT_SUPPORTED;
  }

  // --- Range ---
  // The COMPILED ceiling of each arm (arms/limits.h): light 57 600 s (it is a
  // state), pump 300 s, the rest 3600 s. It is the same one the server calls
  // `hardCeilingFor`. The effective (configured, lower) ceiling is applied by
  // each arm when it executes.
  const bool isLight = strcmp(doc["arm"].as<const char*>(), "light") == 0;
  const float ceiling = (float)arms::limits::compiledCeiling(doc["arm"].as<const char*>());
  const float v = doc["value"].as<float>();
  if (isnan(v) || isinf(v) || v < 0.0f || v > ceiling)
    return Result::VALUE_OUT_OF_RANGE;

  // --- Copy, rejecting whatever does not fit ---
  if (!copyExact(output.arm, MAX_ARM, doc["arm"]) ||
      !copyExact(output.action, MAX_ACTION, doc["action"]) ||
      !copyExact(output.decision_id, MAX_DECISION, doc["decision_id"])) {
    memset(&output, 0, sizeof(output));
    return Result::STRING_TOO_LONG;
  }

  // `unit` is optional: without it the arm's default unit is assumed.
  if (!doc["unit"].isNull()) {
    if (!doc["unit"].is<const char*>()) {
      memset(&output, 0, sizeof(output));
      return Result::WRONG_TYPE;
    }
    if (!copyExact(output.unit, MAX_UNIT, doc["unit"])) {
      memset(&output, 0, sizeof(output));
      return Result::STRING_TOO_LONG;
    }
  }

  output.value = v;

  if (isLight) {
    const Result rl = readLightExtras(doc, output);
    if (rl != Result::OK) {
      memset(&output, 0, sizeof(output));
      return rl;
    }
  }
  return Result::OK;
}

size_t extractDecisionId(const char* json, size_t length,
                         char* destination, size_t capacity) {
  if (!destination || capacity == 0) return 0;
  destination[0] = '\0';
  if (!json || length == 0) return 0;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok) return 0;
  if (!doc.is<JsonObject>()) return 0;
  if (!doc["decision_id"].is<const char*>()) return 0;

  if (!copyExact(destination, capacity, doc["decision_id"])) {
    destination[0] = '\0';
    return 0;
  }
  return strlen(destination);
}

Result parseHelloResponse(const char* json, size_t length,
                                HelloResponse& output) {
  memset(&output, 0, sizeof(output));
  output.branch = HelloBranch::ERROR_BACKEND;
  // Factory defaults BEFORE reading anything: this way any branch other than
  // PAIRED/TOKEN_DELIVERED (a, b, error) leaves these fields in a sane state
  // instead of half-initialized memory, in case the caller reads them
  // carelessly outside those two branches.
  output.light_exposure_present = false;
  output.light_exposure = 0;
  output.light_gain = 0;
  output.light_brightness = 60;
  setDefaultPhotoProfile(output.camera_profile);
  output.firmware_update.exists = false;
  output.firmware_update.version[0] = '\0';
  output.firmware_update.url[0] = '\0';
  output.firmware_update.sha256[0] = '\0';

  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  // --- Error body: { error, code } ---
  // The `code` is what the firmware interprets; the `error` is prose.
  if (!doc["code"].isNull()) {
    if (!doc["code"].is<const char*>()) return Result::WRONG_TYPE;
    if (!copyExact(output.code, MAX_CODE, doc["code"]))
      return Result::STRING_TOO_LONG;
    // (a) Invalid brand: terminal state, the brand_key will not change by itself.
    // Any other code is final or retryable depending on the error code, but it
    // is not "this node is not from the brand": the caller decides by `code`.
    output.branch = (strcmp(output.code, "BRAND_INVALID") == 0)
                    ? HelloBranch::INVALID_BRAND
                    : HelloBranch::ERROR_BACKEND;
    return Result::OK;
  }

  // --- Success body (200) ---
  if (doc["recognized"].isNull()) return Result::MISSING_FIELD;
  if (!doc["recognized"].is<bool>()) return Result::WRONG_TYPE;
  if (!doc["recognized"].as<bool>()) {
    // A rejection is a VALID response, not a parse error.
    output.branch = HelloBranch::INVALID_BRAND;
    return Result::OK;
  }

  // Without `paired` there is no way to tell (b) from (c). No guessing: it is
  // treated as a missing field and the node retries, which is the retryable outcome.
  if (doc["paired"].isNull()) return Result::MISSING_FIELD;
  if (!doc["paired"].is<bool>()) return Result::WRONG_TYPE;

  if (!doc["paired"].as<bool>()) {
    // (b) Valid brand, node not yet paired with a plant. The node does NOT stop:
    // it sleeps and comes back. It is the state of every freshly flashed kit.
    const Result r = readOptionalInt(doc, "retry_after_s", 1, 86400,
                                           300, output.retry_after_s);
    if (r != Result::OK) return r;
    output.branch = HelloBranch::UNPAIRED;
    // The device_token is deliberately NOT read here: without a valid pairing_code
    // /hello hands out no credentials, so a token in this branch is a malformed
    // body and is ignored instead of being stored in NVS.
    return Result::OK;
  }

  // (c) and (d): paired. plant_id and plant_name are never read.
  const Result r = readOptionalInt(doc, "next_interval_min", cadence::INTERVAL_MIN_MIN,
                                         cadence::INTERVAL_MIN_MAX,
                                         0, output.next_interval_min);
  if (r != Result::OK) return r;

  // The server settings: light_exposure/gain/brightness/camera_profile/
  // firmware_update. They are read in both branches (c) and (d), before the
  // `return` of each decides which one it is.
  const Result rSettings = readServerSettings(doc,
      output.light_exposure_present, output.light_exposure, output.light_gain,
      output.light_brightness, output.camera_profile, output.firmware_update);
  if (rSettings != Result::OK) return rSettings;

  if (doc["device_token"].isNull()) {
    output.branch = HelloBranch::PAIRED;      // (c) the token is already in NVS
    return Result::OK;
  }
  if (!doc["device_token"].is<const char*>()) return Result::WRONG_TYPE;
  if (!copyExact(output.device_token, MAX_DEVICE_TOKEN, doc["device_token"])) {
    output.device_token[0] = '\0';
    return Result::STRING_TOO_LONG;
  }
  output.branch = HelloBranch::TOKEN_DELIVERED;  // (d) pairing_code exchange
  return Result::OK;
}

Result parseInterval(const char* json, size_t length, uint16_t& minutes) {
  CapabilitiesResponse r;
  const Result res = parseCapabilitiesResponse(json, length, r);
  minutes = (res == Result::OK) ? r.next_interval_min : 0;
  return res;
}

Result parseCapabilitiesResponse(const char* json, size_t length,
                                       CapabilitiesResponse& output) {
  memset(&output, 0, sizeof(output));
  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;

  if (doc["next_interval_min"].isNull()) return Result::MISSING_FIELD;
  if (!doc["next_interval_min"].is<int>()) return Result::WRONG_TYPE;

  const int v = doc["next_interval_min"].as<int>();
  // An interval of 0 would leave the node measuring non-stop; one above 48 h (2880) would
  // leave it silent for two and a half days. Both are rejected.
  if (!cadence::intervalValid(v)) return Result::VALUE_OUT_OF_RANGE;

  output.next_interval_min = (uint16_t)v;
  output.next_read_at  = readOptionalEpoch(doc, "next_read_at");
  output.next_photo_at = readOptionalEpoch(doc, "next_photo_at");
  return Result::OK;
}

Result parseReadingsResponse(const char* json, size_t length,
                                   ReadingsResponse& output) {
  memset(&output, 0, sizeof(output));
  output.light_brightness = 60;
  setDefaultPhotoProfile(output.camera_profile);

  if (!json || length == 0) return Result::INVALID_JSON;

  JsonDocument doc;
  if (deserializeJson(doc, json, length) != DeserializationError::Ok)
    return Result::INVALID_JSON;
  if (!doc.is<JsonObject>()) return Result::INVALID_JSON;

  if (doc["ack"].isNull()) return Result::MISSING_FIELD;
  if (!doc["ack"].is<bool>()) return Result::WRONG_TYPE;
  output.ack = doc["ack"].as<bool>();

  if (!doc["duplicate"].isNull()) {
    if (!doc["duplicate"].is<bool>()) return Result::WRONG_TYPE;
    output.duplicate = doc["duplicate"].as<bool>();
  }

  const Result r = readOptionalInt(doc, "next_interval_min", cadence::INTERVAL_MIN_MIN,
                                         cadence::INTERVAL_MIN_MAX,
                                         0, output.next_interval_min);
  if (r != Result::OK) return r;
  output.next_read_at  = readOptionalEpoch(doc, "next_read_at");
  output.next_photo_at = readOptionalEpoch(doc, "next_photo_at");

  return readServerSettings(doc, output.light_exposure_present,
      output.light_exposure, output.light_gain, output.light_brightness,
      output.camera_profile, output.firmware_update);
}

}  // namespace protocol
