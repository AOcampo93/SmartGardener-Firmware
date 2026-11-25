// ===========================================================================
// control.h — The node's control channel: `ctl_cmd` and POST /api/device/ctl/result.
// PURE logic, without Arduino.h: it compiles and is tested on the desktop with
// `pio test -e native`.
//
// Four commands (`kind`, CLOSED list): `selftest` (repeat the self-test),
// `config` (replace the configuration and persist it), `reboot` and `sensor_read`
// (reserved: this firmware does not implement it and answers `unsupported`).
//
// The usual rule: whatever arrives over MQTT comes from the network. The callback
// only PARSES and validates (this file); the work (measuring, persisting to NVS,
// talking HTTPS) is done in loop() (main.cpp). And it ALWAYS answers, with the same
// `request_id` and `kind`, before the server gives the command up for lost (90 s).
//
// What the node NEVER sends, because the server rejects it with 422 and the whole
// result would be lost: an `ok:true` with a failure `reason`, an `ok:false` without
// a `reason` or with `unverified`, a `reason` outside the closed list. The builders
// here check this (they return 0).
// ===========================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "arms/remote_logic.h"
#include "protocol/protocol.h"

namespace protocol {

// ---------------------------------------------------------------------------
// The commands
// ---------------------------------------------------------------------------
enum class KindCtl : uint8_t { NONE, SELFTEST, CONFIG, REBOOT, SENSOR_READ };

// The text from the command vocabulary ("" for NONE).
const char* kindName(KindCtl k);

// --- The configuration the node applies -------------------------------------
// A COMPLETE snapshot: whatever does not arrive goes back to its factory value. All
// fields are fixed-width with no hidden padding: it is stored as is in NVS
// (`magic` detects a foreign blob or one from another version; the limits are
// validated again on load, because NVS is just another input).
constexpr uint32_t CONFIG_MAGIC = 0x4A433031;   // "JC01"
constexpr int32_t  CONFIG_VERSION_MAX = 2147483647;
constexpr int32_t  SOIL_FACTORY_DEFAULT = -1;       // in soil_dry / soil_wet: use the config.h values
constexpr int32_t  SOIL_ADC_MAX = 4095;
constexpr int32_t  SOIL_MIN_SEPARATION = 200;  // dry - wet, same as the server

struct NodeConfig {
  uint32_t magic;
  int32_t  version;            // `config_version`; 0 = never configured
  uint32_t max_light_s;          // `max_value` per arm; 0 = not configured -> the compiled ceiling
  uint32_t max_pump_s;
  uint32_t max_fan_s;
  int32_t  soil_dry;         // `dry_adc` / `wet_adc`; SOIL_FACTORY_DEFAULT = factory values
  int32_t  soil_wet;
  uint32_t light_wait_ms;      // lamp parameters (arms/remote_logic.h)
  uint32_t light_pause_ms;
  uint32_t light_repetitions;
};

// Everything at factory values and `version` 0.
NodeConfig factoryConfig();
// Does everything meet its limits? This is checked when loading from NVS and before applying.
// The `max_*` ceilings are 0 (not configured) or 1..the arm's compiled ceiling; the probe,
// both factory values or 0..4095 with at least SOIL_MIN_SEPARATION between them; the lamp,
// within the limits of remote_logic.h.
bool configValid(const NodeConfig& c);

constexpr size_t MAX_SENSOR_NAME = 24;

struct CtlCommand {
  KindCtl type;                          // NONE if the kind is not in the list
  char    request_id[MAX_REQUEST_ID];    // empty if it was not a UUID v4: nobody to answer
  NodeConfig config;                     // only with CONFIG and OK
  char    sensor[MAX_SENSOR_NAME];       // only with SENSOR_READ ("" if absent)
};

// Parses a `ctl_cmd` command. OK = ready to be handled. In any other case:
//   · empty `request_id` -> garbage, no answer;
//   · `type` NONE (unknown kind) -> the node does not guess, no answer (the server
//     rejects a result whose kind is outside the list);
//   · `type` = CONFIG with another result -> the configuration is not valid: the answer is
//     `ok:false, error:"invalid"` and NOTHING is applied.
// A `config` with a `max_value` above the compiled ceiling, an unknown parameter,
// an inconsistent calibration or a wrong type is invalid AS A WHOLE (all or nothing).
Result parseCtlCommand(const char* json, size_t length, CtlCommand& output);

// ---------------------------------------------------------------------------
// The diagnostic result
// ---------------------------------------------------------------------------
// The CLOSED list of reasons. NONE = `reason: null` (really tested).
enum class DiagReason : uint8_t {
  NONE, NO_RESPONSE, DISCONNECTED, SHORT, OUT_OF_RANGE, NO_EFFECT, ERROR, UNVERIFIED,
};
const char* reasonName(DiagReason m);   // "" for NONE

// The measurement that backs the verdict, up to 3 keys (the server accepts 6): the probe's
// ADC `raw` for calibrating it, the DHT11's temp/hum... A NAN value is not sent.
constexpr size_t MAX_SAMPLE = 3;
struct DiagSample {
  const char* key[MAX_SAMPLE];
  float       value[MAX_SAMPLE];
  uint8_t     n;
};

struct DiagElement {
  const char* type;      // from the sensor or arm vocabulary
  bool        ok;
  DiagReason  reason;
  DiagSample sample;
};

// A sensor's state in a READING (`sensor_status`): a subset of the reasons.
enum class SensorState : uint8_t { OK, NO_RESPONSE, DISCONNECTED, OUT_OF_RANGE };
const char* stateName(SensorState e);

// The diagnostic reason that corresponds to a reading state (OK -> NONE).
DiagReason stateReason(SensorState e);

struct SensorStateEntry {
  const char*  type;
  SensorState state;
};
constexpr size_t MAX_SENSOR_STATES = 8;

// What goes in EVERY `/readings` besides `reading`. `config_version` < 0 = not
// sent; without states (nullptr / 0) there is no `sensor_status`.
struct ExtrasReading {
  int32_t               config_version;
  const SensorStateEntry* states;
  size_t                nStates;
};

// --- Classification of measurements (pure logic, used by sensors/ and the selftest) ---
// Soil probe ADC (average of 32 samples, 0-4095). Stuck at the ceiling (>= 4090): loose
// wire, `disconnected`; stuck at zero (<= 5): `short`. Outside those extremes, OK.
constexpr int SOIL_RAW_DISCONNECTED = 4090;
constexpr int SOIL_RAW_SHORT        = 5;
struct SensorVerdict {
  SensorState state;    // the one for the reading
  DiagReason   reason;  // the one for the diagnostic: here `short` does exist
};
SensorVerdict classifySoil(int rawAverage);
// DHT11. `replied`: a frame arrived (temp and hum are not NAN). A frame with values outside the
// datasheet range is `out_of_range`; without a frame, `no_response`.
SensorVerdict classifyAir(bool replied, bool credibleFrame);

// ---------------------------------------------------------------------------
// Builders for POST /api/device/ctl/result. 0 if it does not fit or would violate the contract.
// ---------------------------------------------------------------------------
size_t buildSelftestResult(char* destination, size_t capacity, const char* device_id,
                                  const char* request_id,
                                  const DiagElement* sensors, size_t nSensors,
                                  const DiagElement* arms, size_t nArms);
// The `config_version` applied (the command's).
size_t buildConfigResult(char* destination, size_t capacity, const char* device_id,
                                const char* request_id, int32_t config_version);
// reboot ok: `error` nullptr. With `error` (busy | unsupported | invalid | error) -> ok:false.
// `kind` is in the closed list (any of the four).
size_t buildCtlResult(char* destination, size_t capacity, const char* device_id,
                             const char* request_id, KindCtl kind, const char* error);

// ---------------------------------------------------------------------------
// The node's `features`: what it declares in every /capabilities: `ctl`,
// `heartbeat`, `interval_2880`, `next_read_at` and `next_photo_at`.
// ---------------------------------------------------------------------------
extern const char* const NODE_FEATURES[];
extern const size_t      N_NODE_FEATURES;

}  // namespace protocol
