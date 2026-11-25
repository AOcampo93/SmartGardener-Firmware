// ===========================================================================
// protocol.h — The node's messages: the shapes of `/api/device/*`, the arm
// vocabulary and the branches of the handshake. This file implements the
// server's contract; it does not reinterpret it. If anything diverges, the
// server contract wins.
//
// This file and its .cpp deliberately do NOT include Arduino.h: they are pure
// logic, so they compile and are tested on the desktop with
// `pio test -e native`, without a board. It is the part of the firmware that
// can be verified most automatically, which is why it was written first.
//
// Golden rule of parsing: a command arriving over MQTT comes from the network,
// and whoever writes it is an LLM. Everything that comes in is validated —
// missing fields, wrong types, absurd values, strings that are too long and
// vocabulary outside the closed list — before a single arm is touched.
// ===========================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol/ir_codes.h"

namespace protocol {

// --- Limits of the protocol strings -------------------------------------
// An overflow here would be a security flaw, not a style issue: the JSON
// comes from the network. Sizes are chosen with margin over real usage.
constexpr size_t MAX_ARM          = 32;
constexpr size_t MAX_ACTION       = 32;
constexpr size_t MAX_UNIT       = 16;
constexpr size_t MAX_DECISION     = 40;   // UUID = 36 characters + null
constexpr size_t MAX_DEVICE_ID    = 32;
constexpr size_t MAX_READING_ID   = 37;   // UUID v4 = 36 characters + null
constexpr size_t MAX_DEVICE_TOKEN = 64;
constexpr size_t MAX_CODE       = 32;   // the server's stable error `code`

// --- Photometer, on-demand photo and OTA ------------------------------------
constexpr size_t MAX_KIND        = 16;    // "sweep_fuerte" is the longest
constexpr size_t MAX_REQUEST_ID  = 37;    // UUID v4 + null, same as a reading_id
constexpr size_t MAX_FW_VERSION  = 16;    // "255.255.255" with margin
constexpr size_t MAX_FW_URL      = 128;
constexpr size_t MAX_SHA256_HEX  = 65;    // 64 hex + null
constexpr size_t MAX_FRAME_SIZE  = 8;     // "SVGA" | "VGA" | "QVGA" + null

// (This is the ceiling for an arm that has none of its own. The per-arm ceilings
// -pump 300 s, fan 3600 s, light 57 600 s- live in arms/limits.h, which is
// what parseOrder() consults; VALUE_MAX and LIGHT_VALUE_MAX are kept equal
// to the ones there, and a static_assert in protocol.cpp enforces it.)
// Safety ceiling for `value`. An order to "water for 90000 seconds" is a
// mistake or an attack; either way the node must not obey it. This global
// ceiling is what separates a disproportionate `value` from a pump running
// for twelve hours.
constexpr float VALUE_MAX = 3600.0f;

// Light is the exception: it is a state, and its timer goes up to 16 h (the
// longest useful photoperiod for a plant). 57 600 fits in a uint16_t. For
// longer, it is switched on and held (value 0). The other arms keep VALUE_MAX.
constexpr float LIGHT_VALUE_MAX = 57600.0f;
constexpr size_t MAX_BUTTON = 49;   // name of an extra button: 48 B UTF-8 + null
constexpr uint8_t LIGHT_MAX_STEPS = 5;   // `light:dim`, steps 1-5

// ---------------------------------------------------------------------------
// Sensor reading
// A missing sensor yields NAN, which is serialized as `null`.
// ---------------------------------------------------------------------------
struct Reading {
  float air_temp;
  float air_humidity;
  float soil_moisture;      // 0-100, already normalized (never the raw ADC value)
  float soil_temp;
  float light_value;        // light is NOT called light_lux and is never
  const char* light_unit;   // sent without a unit. "lux" | "relative" |
                             // "luma" (camera photometer).
  // Natural/artificial breakdown: only the camera photometer provides it, since
  // it controls the artificial source and can measure with the light off.
  // An LDR cannot separate them: it sends both keys present and set to NAN,
  // which is serialized as null.
  float light_natural;      // with the artificial source off
  float light_artificial;   // total - natural
  // Raw 0-255 values from the camera photometer: the node NO LONGER
  // normalizes — the server does that with the calibration in force at that
  // moment. An LDR-only node always sends them as NAN: they only make sense
  // for light_unit=="luma". See sensors/light.h for when they are actually
  // filled in.
  float light_raw_natural;
  float light_raw_artificial;
  float npk_n, npk_p, npk_k;
  uint32_t ts_device;       // node epoch, informational. 0 = no time.
  char reading_id[MAX_READING_ID];  // node-generated UUID v4, one per reading
};

// Leaves every field at NAN, without unit, without time and without reading_id:
// the "nothing measured yet" state.
void initialize(Reading& l);

// Sets a reading's reading_id. Rejects (returns false) whatever does not fit
// instead of truncating: a truncated UUID would break idempotency, which is
// exactly what prevents a retry from duplicating the row.
bool setReadingId(Reading& l, const char* reading_id);

// ---------------------------------------------------------------------------
// Photo profile — controlled by the server.
// It ALWAYS has a value: it does not depend on calibration, so a freshly
// paired node (no /hello yet) takes photos with the factory profile
// (SVGA, quality 12).
// ---------------------------------------------------------------------------
struct PhotoProfile {
  int  discard_frames;              // 0-10, default 3
  int  wb_mode;                     // 0-4,  default 0 (auto)
  int  saturation;                  // -2..2, default 0
  int  jpeg_quality;                // 4-63, default 12
  char frame_size[MAX_FRAME_SIZE];  // "QVGA" | "VGA" | "SVGA", default "SVGA"
};

// Sets `p` to the factory profile. It is called BEFORE reading the JSON of
// /hello or /readings: a key missing from `camera_profile` is not an error,
// it means "use that key's default" — it never leaves a field unset.
void setDefaultPhotoProfile(PhotoProfile& p);

// Pending firmware update: it travels over MQTT (ota_cmd, immediate) AND over
// /hello or /readings (as a fallback, same pattern as light_exposure).
// `exists=false` is the contract's `null`: "no update pending".
struct FirmwareUpdate {
  bool exists;
  char version[MAX_FW_VERSION];
  char url[MAX_FW_URL];
  char sha256[MAX_SHA256_HEX];
};

// ---------------------------------------------------------------------------
// Order received over MQTT
// The arm and the action are separate, and both come from closed lists.
// ---------------------------------------------------------------------------
//
// `light` adds, ONLY for that arm: `ir` with the buttons the order needs
// (`on`/`off`/`press`/`step`), `button` (name of an extra button, informational)
// and, in `dim`, `direction` and `steps`.
struct Order {
  char  arm[MAX_ARM];
  char  action[MAX_ACTION];
  float value;
  char  unit[MAX_UNIT];
  char  decision_id[MAX_DECISION];

  IrCode ir_on;       // `present` = false if the order did not carry it
  IrCode ir_off;
  IrCode ir_press;
  IrCode ir_step;
  char     button[MAX_BUTTON];   // "" if absent or it did not fit (informational only)
  int8_t   direction;           // dim: +1 = up, -1 = down, 0 = not a dim
  uint8_t  steps;               // dim: 1-5, 0 = not a dim
};

enum class Result {
  OK,
  INVALID_JSON,          // not JSON, or truncated
  MISSING_FIELD,         // a required field is missing
  WRONG_TYPE,            // e.g. value arrives as a string
  VALUE_OUT_OF_RANGE,    // negative, NaN, or above VALUE_MAX
  STRING_TOO_LONG,       // does not fit in the buffer: rejected, not truncated
  BUFFER_TOO_SMALL,      // when building: the destination is too small
  NOT_SUPPORTED,         // `arm`/`action` outside the closed vocabulary
};

// Readable name of the result, for the serial logs.
const char* name(Result r);

// Translation to the CLOSED vocabulary of the ACK's `result`:
// ok · timeout · not_installed · unsupported · error.
// Every parse failure other than unknown vocabulary is "error": the backend
// has no need to learn the firmware's internal codes.
const char* resultAck(Result r);

// Is (arm, action) a pair from the closed vocabulary? Exposed so the arms
// layer can reuse exactly the same list and no second copy appears that
// could diverge.
bool orderSupported(const char* arm, const char* action);

// ---------------------------------------------------------------------------
// Descriptors for the self-test
// ---------------------------------------------------------------------------
// `unit` is REQUIRED for the `light` sensor and ignored for the rest: it is
// the unit against which the backend validates each reading's `light_unit`.
// Without it, /readings would answer 422 forever.
struct SensorInfo { const char* type; const char* model; bool ok; const char* unit; };
struct ArmInfo  { const char* type; const char* channel; bool ok; };

// ---------------------------------------------------------------------------
// Building outgoing messages.
// They return the bytes written, or 0 if it did not fit in the buffer or the
// data violates the contract (in which case NO half-built message is produced).
// ---------------------------------------------------------------------------

// POST /api/device/hello
// pairing_code may be nullptr: it only travels on the first boot (the token-exchange branch).
size_t buildHello(char* destination, size_t capacity,
                      const char* device_id, const char* brand_key,
                      const char* fw_version, const char* pairing_code);

// POST /api/device/capabilities. Authenticated with X-Device-Token.
// Returns 0 if a `light` sensor comes without a valid unit.
//
// `features`: what the node declares it understands (`ctl`...). nullptr / 0 = no key (the
// body is the plain one). Each: lowercase letters, digits and `_`, up to 32 chars; up to 16 entries. A bad
// one = 0, the self-test is not sent: the server would reject it entirely.
size_t buildCapabilities(char* destination, size_t capacity,
                             const char* device_id, const char* fw_version,
                             const SensorInfo* sensors, size_t nSensors,
                             const ArmInfo* arms, size_t nArms,
                             const char* const* features = nullptr, size_t nFeatures = 0);

// POST /api/device/readings
// The body NEVER carries plant_id: the backend derives the plant from the token.
// image_b64 may be nullptr: if the capture fails, the reading is still sent.
// Returns 0 if the reading has no reading_id (it is mandatory).
//
// `light_on_during_capture`: sibling of `image_b64` in the body, NOT inside
// `reading` — it is not a sensor measurement, it is data about the capture
// itself. ALWAYS present, never optional: without it, a greenish photo caused
// by the light deliberately being on is indistinguishable downstream from a
// badly calibrated white balance.
//
// `extras`: `config_version` and `sensor_status`, siblings of `reading` in the body.
// nullptr = the plain body. Defined in protocol/control.h.
struct ExtrasReading;
size_t buildReadings(char* destination, size_t capacity,
                         const char* device_id,
                         const Reading& reading, const char* image_b64,
                         bool light_on_during_capture,
                         const char* request_id = nullptr,
                         const ExtrasReading* extras = nullptr);

// Publication on jardinero/{device_id}/ack
size_t buildAck(char* destination, size_t capacity,
                    const char* device_id, const char* decision_id,
                    bool executed, const char* result, uint32_t duration_ms);

// ACK with optical verification — ONLY makes sense for
// arm=="light"/action=="on". The three new keys are OPTIONAL in the base ACK
// shape: if `hadVerification` is false (the camera could not measure), they
// are not added at all, and the ACK comes out identical to buildAck()'s.
size_t buildAckWithVerification(char* destination, size_t capacity,
    const char* device_id, const char* decision_id, bool executed,
    const char* result, uint32_t duration_ms, bool hadVerification,
    float lumaBefore, float lumaAfter, bool saturatedAfter);

// MQTT topics, indexed by device_id. They return 0 if they do not fit.
size_t topicCmd(char* destination, size_t capacity, const char* device_id);
size_t topicAck(char* destination, size_t capacity, const char* device_id);

// Further topics, exactly the same pattern as the ones above: one per
// function, indexed by device_id, 0 if they do not fit.
size_t topicPhotometerCmd(char* destination, size_t capacity, const char* device_id);
size_t topicPhotoCmd(char* destination, size_t capacity, const char* device_id);
size_t topicReadCmd(char* destination, size_t capacity, const char* device_id);
size_t topicOtaCmd(char* destination, size_t capacity, const char* device_id);
size_t topicOtaAck(char* destination, size_t capacity, const char* device_id);

// `ir_cmd` (backend -> node, learn a button) and `event`
// (node -> backend: `arm_state` and `boot`).
size_t topicIrCmd(char* destination, size_t capacity, const char* device_id);
size_t topicEvent(char* destination, size_t capacity, const char* device_id);
// `ctl_cmd` (backend -> node: selftest, config, reboot).
size_t topicCtlCmd(char* destination, size_t capacity, const char* device_id);

// ---------------------------------------------------------------------------
// Photometer — calibration sweep and one-off measurement
// ---------------------------------------------------------------------------
struct PhotometerCommand {
  char kind[MAX_KIND];              // "sweep_fuerte" | "sweep_debil" | "medir_ahora"
  char request_id[MAX_REQUEST_ID];
};

// Closed vocabulary for `kind`: one outside the list is NOT_SUPPORTED, just
// like an unknown `arm`/`action` in parseOrder() — the node does not guess.
Result parsePhotometerCommand(const char* json, size_t length,
                                  PhotometerCommand& output);

struct SweepCell {
  int   exposure;
  int   gain;
  float avg;            // NAN if that cell did not measure -> serialized as null
  float pct_saturated;  // 100.0 if it did not measure (sentinel value)
};

// `kind` is "sweep_fuerte" or "sweep_debil": the result must carry the same
// key the order arrived with so the backend knows which calibration step it
// answers.
size_t buildPhotometerSweepResult(char* destination, size_t capacity,
    const char* kind, const char* deviceId, const char* requestId,
    const SweepCell* cells, size_t nCells);

size_t buildPhotometerMeasurementResult(char* destination, size_t capacity,
    const char* deviceId, const char* requestId,
    float rawNatural, float rawArtificial, bool valid);

// Rejection because the light strip is busy ("light_busy") or any other business
// error before attempting HTTPS (e.g. "camera_unavailable").
// `kind` may be nullptr: the photo result does not carry that key.
size_t buildDeviceError(char* destination, size_t capacity,
    const char* kind, const char* deviceId, const char* requestId,
    const char* error);

// Backend's 200 response to POST /api/device/photometer/result. The node
// only needs to know whether it was accepted: `chosen` (the selected
// calibration) is server state and there is no need to keep a copy here.
struct PhotometerResponse {
  bool ack;
  char status[24];   // "esperando_debil" | "completa" | "" (medir_ahora carries no status)
};
Result parsePhotometerResponse(const char* json, size_t length,
                                    PhotometerResponse& output);

// ---------------------------------------------------------------------------
// On-demand photo
// ---------------------------------------------------------------------------
struct PhotoCommand {
  char request_id[MAX_REQUEST_ID];
};
Result parsePhotoCommand(const char* json, size_t length, PhotoCommand& output);

// ---------------------------------------------------------------------------
// "Read now" — read_cmd
// ---------------------------------------------------------------------------
// Order: { "request_id": "<uuid v4>" }. Unlike photo_cmd, here the
// request_id MUST be a well-formed UUID v4 (the backend rejects a malformed
// one with 400 when it arrives in /readings): it is validated on the node so
// a whole reading is not wasted on something the server will throw away.
struct ReadCommand {
  char request_id[MAX_REQUEST_ID];
};
// OK only with a JSON object and a UUID v4 request_id (8-4-4-4-12 hex, version 4,
// variant 8/9/a/b, upper or lower case). Anything else leaves `output`
// zeroed and returns the reason.
Result parseReadCommand(const char* json, size_t length, ReadCommand& output);
bool isUuidV4(const char* text);

// light_on_during_capture: same field and same reason as in buildReadings().
size_t buildPhotoResult(char* destination, size_t capacity,
    const char* deviceId, const char* requestId,
    const char* imageB64, bool lightOnDuringCapture);

// ---------------------------------------------------------------------------
// IR remote — ir_cmd and POST /api/device/ir/result
// ---------------------------------------------------------------------------
constexpr uint8_t IR_TIMEOUT_DEFAULT_S = 20;
constexpr uint8_t IR_TIMEOUT_MIN_S     = 5;
constexpr uint8_t IR_TIMEOUT_MAX_S     = 30;

struct IrCommand {
  char    kind[MAX_KIND];              // today only "learn"
  char    request_id[MAX_REQUEST_ID];
  uint8_t timeout_s;                   // 5-30
};

// `kind` other than "learn" -> NOT_SUPPORTED (the vocabulary is closed).
// `request_id` must be a UUID v4 (the server rejects any other when it receives
// the result). `timeout_s` absent = 20; outside 5-30 it is CLAMPED instead of
// rejected: the node protects itself from an absurd value without losing the learning.
Result parseIrCommand(const char* json, size_t length, IrCommand& output);

// Body of POST /api/device/ir/result. `error` is one of timeout | unsupported |
// receiver_error. 0 if it does not fit or the code has no valid shape.
size_t buildIrOkResult(char* destination, size_t capacity,
                              const char* device_id, const char* request_id,
                              const char* protocol, uint64_t code, uint16_t bits);
size_t buildIrErrorResult(char* destination, size_t capacity,
                                 const char* device_id, const char* request_id,
                                 const char* error);

// ---------------------------------------------------------------------------
// Node events — jardinero/{device_id}/event
// ---------------------------------------------------------------------------
// `state` is one of on | off | unknown. `since`/`until` are UTC epoch in seconds; 0 =
// "omitted" (without NTP time none is made up). `until` only travels with "on".
size_t buildArmStateEvent(char* destination, size_t capacity, const char* device_id,
                               const char* state, uint32_t since, uint32_t until);
// `reason` is optional (nullptr or empty = omitted): letters, digits and `_ . : -`,
// up to 40; if it does not comply, it is omitted rather than sending something the server would discard.
size_t buildBootEvent(char* destination, size_t capacity, const char* device_id,
                           const char* reason);
// Heartbeat: {"device_id":..., "event":"heartbeat"}, nothing else.
size_t buildHeartbeatEvent(char* destination, size_t capacity, const char* device_id);

// ---------------------------------------------------------------------------
// OTA
// ---------------------------------------------------------------------------
struct OtaCommand {
  char version[MAX_FW_VERSION];
  char url[MAX_FW_URL];
  char sha256[MAX_SHA256_HEX];
};

// Rejects (INVALID_JSON/MISSING_FIELD/WRONG_TYPE/VALUE_OUT_OF_RANGE)
// a url without "https://" (a binary that is going to be flashed is never
// downloaded in clear), a sha256 that is not exactly 64 hex characters, or an
// empty version — checking whether the NEW version is acceptable is done by
// ota::compareVersion() further up the chain (net/ota_version.h); this only
// checks the shape of the message.
Result parseOtaCommand(const char* json, size_t length, OtaCommand& output);

// Publication on jardinero/{device_id}/ota_ack. `result` is that topic's own
// closed vocabulary: ok · rejected_pending_verify · rejected_old_version ·
// rejected_malformed · error.
size_t buildOtaAck(char* destination, size_t capacity, const char* deviceId,
    const char* version, const char* result);

// ---------------------------------------------------------------------------
// Parsing of incoming messages
// ---------------------------------------------------------------------------

// Parses an MQTT order. `output` is only valid if it returns OK; on any
// error it is left in a safe state (all zero) so that careless use of the
// return value does not end up driving an arm with garbage.
// An `arm` or an `action` outside the closed vocabulary returns NOT_SUPPORTED:
// the node does not guess, answers the ACK with result "unsupported" and moves nothing.
Result parseOrder(const char* json, size_t length, Order& output);

// Second pass, deliberately MORE permissive than parseOrder(): it extracts
// only `decision_id`, without validating `arm`/`action`/`value`.
//
// parseOrder() leaves `output.decision_id` empty on ANY error, on purpose
// (safe state) — but "the order is garbage" and "there is no decision_id to
// notify" are not the same thing. The contract requires that even a rejected
// order (broken JSON, unknown vocabulary, value out of range...) be answered
// with its own decision_id if the JSON carries it and it fits; if it does not
// fit or cannot be read, there is nobody to notify and no ACK is sent.
// Returns the bytes copied into `destination`, or 0 if there is no readable
// decision_id (broken JSON, missing field, wrong type, or it does not fit in
// `capacity` — it is never truncated, same criterion as parseOrder()).
size_t extractDecisionId(const char* json, size_t length,
                         char* destination, size_t capacity);

// ---------------------------------------------------------------------------
// Response to POST /api/device/hello — the four branches
// ---------------------------------------------------------------------------
enum class HelloBranch {
  INVALID_BRAND,    // (a) 403 BRAND_INVALID -> terminal state, no retry
  UNPAIRED,         // (b) 200 paired:false -> sleeps retry_after_s and RETRIES
  PAIRED,           // (c) 200 paired:true  -> starts the self-test
  TOKEN_DELIVERED,  // (d) 200 paired:true + device_token (pairing_code exchange)
  ERROR_BACKEND,    //     any other error body; see `code`
};

struct HelloResponse {
  HelloBranch branch;
  uint16_t  retry_after_s;      // only in UNPAIRED
  uint16_t  next_interval_min;  // in PAIRED / TOKEN_DELIVERED; 0 = keep current
  char      device_token[MAX_DEVICE_TOKEN];  // ONLY in TOKEN_DELIVERED
  char      code[MAX_CODE];              // the error `code` if it is an error

  // --- Server settings: only useful in PAIRED / TOKEN_DELIVERED,
  // but with a sane default in ANY branch (never uninitialized memory if the
  // caller reads them carelessly in another branch) ---
  bool    light_exposure_present;   // false = not calibrated (atomic with
  int     light_exposure;            // light_gain — both or neither)
  int     light_gain;
  uint8_t light_brightness;          // 10-100, ALWAYS has a value (default 60)
  PhotoProfile camera_profile;         // ALWAYS has a value (with defaults)
  FirmwareUpdate firmware_update;
};

// Classifies the /hello body. It NEVER extracts plant_id or plant_name: the node
// neither knows nor needs them. The device_token is only extracted in branch (d);
// a body with paired:false that carries a token is malformed and the token is
// ignored (without a valid pairing_code the server hands out nothing).
Result parseHelloResponse(const char* json, size_t length,
                                HelloResponse& output);

// Response to /device/capabilities: the backend sets the period. NEVER used
// for /device/readings — that response carries five more keys (see
// parseReadingsResponse, below) that this function would silently ignore.
Result parseInterval(const char* json, size_t length, uint16_t& minutes);

// The same, with the schedule fields: next_read_at / next_photo_at, UTC epoch in
// seconds, 0 = absent (or malformed: a broken schedule field does not discard the response).
// The interval accepts 1..2880.
struct CapabilitiesResponse {
  uint16_t next_interval_min;
  uint32_t next_read_at;
  uint32_t next_photo_at;
};
Result parseCapabilitiesResponse(const char* json, size_t length,
                                       CapabilitiesResponse& output);

// ---------------------------------------------------------------------------
// Response to POST /api/device/readings — besides next_interval_min, it carries
// the same five settings as /hello (c)/(d) — the FALLBACK channel for a node
// that missed the MQTT photometer_cmd/ota_cmd. Without this parser the node
// would have no way to pick up brightness/profile/update on the fallback channel.
// ---------------------------------------------------------------------------
struct ReadingsResponse {
  bool     ack;
  bool     duplicate;
  uint16_t next_interval_min;        // 0 = keep the current one; 1..2880
  uint32_t next_read_at;             // UTC epoch in s; 0 = absent
  uint32_t next_photo_at;            // same

  bool     light_exposure_present;  // same as HelloResponse: atomic with gain
  int      light_exposure;
  int      light_gain;
  uint8_t  light_brightness;
  PhotoProfile camera_profile;
  FirmwareUpdate firmware_update;
};

Result parseReadingsResponse(const char* json, size_t length,
                                   ReadingsResponse& output);

}  // namespace protocol
