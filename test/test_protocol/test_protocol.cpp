// ===========================================================================
// Protocol tests — they run on the host machine, no board needed:
//     pio test -e native
//
// They cover what can be tested automatically: building and parsing the four
// messages, and above all rejecting malformed input. A command arrives from the
// network and is written by an LLM; if the parser swallows garbage, the node
// drives an arm with garbage.
//
// The message shapes asserted here come from the server contract, which is the
// normative source for the node <-> backend dialogue.
// ===========================================================================
#include <unity.h>

#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "protocol/protocol.h"

using namespace protocol;

static char buf[2048];

// ---------------------------------------------------------------------------
// Order parsing — the happy path
// ---------------------------------------------------------------------------
void test_order_valid(void) {
  const char* json =
    "{\"decision_id\":\"d7f3-uuid\",\"arm\":\"valve\",\"action\":\"open\","
    "\"value\":25,\"unit\":\"s\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("valve", o.arm);
  TEST_ASSERT_EQUAL_STRING("open", o.action);
  TEST_ASSERT_EQUAL_STRING("s", o.unit);
  TEST_ASSERT_EQUAL_STRING("d7f3-uuid", o.decision_id);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, o.value);
}

void test_order_without_unit_is_valid(void) {
  // `unit` is optional: the arm applies its default unit. The canopy takes
  // neither a value nor a unit in the order table.
  const char* json =
    "{\"arm\":\"canopy\",\"action\":\"up\",\"value\":0,\"decision_id\":\"abc\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.unit);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, o.value);   // 0 is a legitimate value
}

void test_closed_vocabulary_complete(void) {
  // The whole order table: every pair that exists and a few that do not.
  TEST_ASSERT_TRUE(orderSupported("valve",  "open"));
  TEST_ASSERT_TRUE(orderSupported("light",  "on"));
  TEST_ASSERT_TRUE(orderSupported("light",  "off"));
  TEST_ASSERT_TRUE(orderSupported("fan",    "on"));
  TEST_ASSERT_TRUE(orderSupported("fan",    "off"));
  TEST_ASSERT_TRUE(orderSupported("heater", "on"));
  TEST_ASSERT_TRUE(orderSupported("heater", "off"));
  TEST_ASSERT_TRUE(orderSupported("doser",  "dose"));
  TEST_ASSERT_TRUE(orderSupported("canopy", "up"));
  TEST_ASSERT_TRUE(orderSupported("canopy", "down"));

  TEST_ASSERT_FALSE(orderSupported("pump", "open"));    // invented arm
  TEST_ASSERT_FALSE(orderSupported("valve", "close"));  // invented action
  TEST_ASSERT_FALSE(orderSupported("valve", "up"));     // action belonging to another arm
  TEST_ASSERT_FALSE(orderSupported("Valve", "open"));   // case-sensitive
  TEST_ASSERT_FALSE(orderSupported(nullptr, "open"));
  TEST_ASSERT_FALSE(orderSupported("valve", nullptr));
}

// ---------------------------------------------------------------------------
// Order parsing — everything it must reject
// ---------------------------------------------------------------------------
void test_order_broken_json(void) {
  const char* json = "{\"arm\":\"valve\", this is not json";
  Order o;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseOrder(json, strlen(json), o));
}

void test_order_empty(void) {
  Order o;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseOrder("", 0, o));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseOrder(nullptr, 10, o));
}

void test_order_not_an_object(void) {
  const char* json = "[1,2,3]";
  Order o;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseOrder(json, strlen(json), o));
}

void test_order_without_decision_id(void) {
  // Without a decision_id the backend could never close the loop.
  const char* json = "{\"arm\":\"valve\",\"action\":\"open\",\"value\":25}";
  Order o;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseOrder(json, strlen(json), o));
}

void test_order_without_action(void) {
  const char* json = "{\"arm\":\"valve\",\"value\":25,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseOrder(json, strlen(json), o));
}

void test_order_from_the_old_contract_is_rejected(void) {
  // The old command format merged arm and action into `cmd` and put the arm
  // in `actuator`, in Spanish. That message no longer exists: without `arm`
  // and `action` it is an incomplete command, and nothing is driven.
  const char* json =
    "{\"cmd\":\"abrir_valvula\",\"actuator\":\"valvula_riego\","
    "\"value\":25,\"unit\":\"segundos\",\"decision_id\":\"d7f3-uuid\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.arm);
  TEST_ASSERT_EQUAL_STRING("", o.action);
}

void test_order_unknown_arm_is_unsupported(void) {
  // For an unknown `arm` the node does not guess. It answers "unsupported"
  // and moves nothing — the sender of these strings is an LLM.
  const char* json =
    "{\"arm\":\"flamethrower\",\"action\":\"on\",\"value\":25,"
    "\"decision_id\":\"x\"}";
  Order o;
  memset(&o, 0xAB, sizeof(o));               // deliberately dirtied
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, parseOrder(json, strlen(json), o));
  // And the Order is left zeroed: nobody can drive an arm with this.
  TEST_ASSERT_EQUAL_STRING("", o.arm);
  TEST_ASSERT_EQUAL_STRING("", o.action);
  TEST_ASSERT_EQUAL_STRING("", o.unit);
  TEST_ASSERT_EQUAL_STRING("", o.decision_id);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, o.value);
}

void test_order_unknown_action_is_unsupported(void) {
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"flood\",\"value\":25,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.arm);
}

void test_order_action_of_another_arm_is_unsupported(void) {
  // "up" exists, but it belongs to the canopy. A valve does not go up.
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"up\",\"value\":1,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.action);
}

void test_order_very_long_arm_is_unsupported(void) {
  // A 60-character string is not in the closed list, so it is
  // rejected before it gets anywhere near a buffer.
  const char* json =
    "{\"arm\":\"brazo_con_un_nombre_absurdamente_largo_que_no_cabe_ni_de_lejos\","
    "\"action\":\"open\",\"value\":25,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.arm);
}

void test_order_value_as_string(void) {
  // "25" is not 25. Silently accepting it would mean accepting anything.
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"open\",\"value\":\"25\","
    "\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseOrder(json, strlen(json), o));
}

void test_order_arm_as_number(void) {
  const char* json =
    "{\"arm\":42,\"action\":\"open\",\"value\":25,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseOrder(json, strlen(json), o));
}

void test_order_negative_value(void) {
  // "Water -25 seconds" means nothing. It is not obeyed.
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"open\",\"value\":-25,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOrder(json, strlen(json), o));
}

void test_order_absurd_value(void) {
  // A 90000 s watering would empty the tank and drown the plant. The per-arm
  // limit is left open by the contract; until then this global ceiling rules.
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"open\",\"value\":90000,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOrder(json, strlen(json), o));
}

void test_order_exact_limit_is_accepted(void) {
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"open\",\"value\":300,\"decision_id\":\"x\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(json, strlen(json), o));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 300.0f, o.value);
}

void test_order_decision_id_too_long(void) {
  // 60 characters in a 40-character field: it is rejected, NOT truncated. A
  // truncated decision_id would come back in the ACK with an id the backend
  // does not recognize, and the order would stay unexecuted forever.
  const char* json =
    "{\"arm\":\"valve\",\"action\":\"open\",\"value\":25,"
    "\"decision_id\":\"550e8400-e29b-41d4-a716-446655440000-y-un-rabo-de-mas\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::STRING_TOO_LONG, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.decision_id);
  TEST_ASSERT_EQUAL_STRING("", o.arm);
}

void test_order_unit_too_long(void) {
  const char* json =
    "{\"arm\":\"doser\",\"action\":\"dose\",\"value\":25,\"decision_id\":\"x\","
    "\"unit\":\"mililitros_por_hora_de_riego\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::STRING_TOO_LONG, parseOrder(json, strlen(json), o));
  TEST_ASSERT_EQUAL_STRING("", o.arm);
}

void test_rejected_order_leaves_a_safe_state(void) {
  // If the caller ignores the return value, it must not find garbage that
  // makes it drive a real arm.
  const char* bad =
    "{\"arm\":\"valve\",\"action\":\"open\",\"value\":-1,\"decision_id\":\"z\"}";
  Order o;
  memset(&o, 0xAB, sizeof(o));               // deliberately dirtied
  parseOrder(bad, strlen(bad), o);
  TEST_ASSERT_EQUAL_STRING("", o.arm);
  TEST_ASSERT_EQUAL_STRING("", o.action);
  TEST_ASSERT_EQUAL_STRING("", o.decision_id);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, o.value);
}

// ---------------------------------------------------------------------------
// extractDecisionId — the order may be broken and still be ACKable
// ---------------------------------------------------------------------------
void test_extract_decision_id_from_unsupported_order(void) {
  // This is exactly the case that motivates the function: an invented `arm`
  // makes parseOrder() wipe `o.decision_id`, but the "unsupported" ACK has
  // to carry the ORIGINAL decision_id so the backend can close the loop.
  const char* json =
    "{\"decision_id\":\"d7f3-uuid\",\"arm\":\"flamethrower\",\"action\":\"on\","
    "\"value\":25}";
  char id[MAX_DECISION];
  const size_t n = extractDecisionId(json, strlen(json), id, sizeof(id));
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_EQUAL_STRING("d7f3-uuid", id);
}

void test_extract_decision_id_from_valid_order(void) {
  const char* json =
    "{\"decision_id\":\"abc\",\"arm\":\"valve\",\"action\":\"open\",\"value\":5}";
  char id[MAX_DECISION];
  TEST_ASSERT_GREATER_THAN(0, extractDecisionId(json, strlen(json), id, sizeof(id)));
  TEST_ASSERT_EQUAL_STRING("abc", id);
}

void test_extract_decision_id_broken_json(void) {
  char id[MAX_DECISION];
  const char* json = "{roto";
  TEST_ASSERT_EQUAL(0u, extractDecisionId(json, strlen(json), id, sizeof(id)));
  TEST_ASSERT_EQUAL_STRING("", id);
}

void test_extract_decision_id_empty_or_null(void) {
  char id[MAX_DECISION];
  TEST_ASSERT_EQUAL(0u, extractDecisionId("", 0, id, sizeof(id)));
  TEST_ASSERT_EQUAL(0u, extractDecisionId(nullptr, 10, id, sizeof(id)));
}

void test_extract_decision_id_not_an_object(void) {
  char id[MAX_DECISION];
  const char* json = "[1,2,3]";
  TEST_ASSERT_EQUAL(0u, extractDecisionId(json, strlen(json), id, sizeof(id)));
}

void test_extract_decision_id_missing(void) {
  char id[MAX_DECISION];
  const char* json = "{\"arm\":\"valve\",\"action\":\"open\",\"value\":25}";
  TEST_ASSERT_EQUAL(0u, extractDecisionId(json, strlen(json), id, sizeof(id)));
}

void test_extract_decision_id_wrong_type(void) {
  char id[MAX_DECISION];
  const char* json = "{\"decision_id\":42}";
  TEST_ASSERT_EQUAL(0u, extractDecisionId(json, strlen(json), id, sizeof(id)));
}

void test_extract_decision_id_too_long_is_not_truncated(void) {
  // Same rule as parseOrder(): a decision_id that does not fit is
  // rejected whole, never cut short (it would come back with an id the backend does not
  // recognize).
  char id[MAX_DECISION];
  const char* json =
    "{\"decision_id\":\"550e8400-e29b-41d4-a716-446655440000-y-un-rabo-de-mas\"}";
  TEST_ASSERT_EQUAL(0u, extractDecisionId(json, strlen(json), id, sizeof(id)));
  TEST_ASSERT_EQUAL_STRING("", id);
}

void test_extract_decision_id_zero_capacity(void) {
  char id[1];
  TEST_ASSERT_EQUAL(0u, extractDecisionId("{\"decision_id\":\"x\"}", 19, id, 0));
}

// ---------------------------------------------------------------------------
// Message building
// ---------------------------------------------------------------------------
void test_hello_minimal(void) {
  const size_t n = buildHello(buf, sizeof(buf), "esp32-a1b2c3d4e5f6",
                                  "CLAVE_DE_PRUEBA", "0.1.0", nullptr);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"device_id\":\"esp32-a1b2c3d4e5f6\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"fw_version\":\"0.1.0\""));
  // Without a pairing_code, the field must not appear at all.
  TEST_ASSERT_NULL(strstr(buf, "pairing_code"));
}

void test_hello_with_pairing_code(void) {
  const size_t n = buildHello(buf, sizeof(buf), "esp32-x", "marca",
                                  "0.1.0", "GRD-4821");
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"pairing_code\":\"GRD-4821\""));
}

void test_hello_short_buffer(void) {
  char small[10];
  TEST_ASSERT_EQUAL(0, buildHello(small, sizeof(small),
                                      "esp32-a1b2c3d4e5f6", "marca", "0.1.0", nullptr));
}

// --- Readings ---------------------------------------------------------
static void testReading(Reading& l) {
  initialize(l);
  TEST_ASSERT_TRUE(setReadingId(l, "9f2c1d84-3b7a-4e51-9c0d-2f6a8b1e4d33"));
  l.air_temp      = 27.4f;
  l.soil_moisture = 38.2f;
  l.ts_device     = 1752600000u;
}

void test_readings_missing_sensor_is_null(void) {
  // NAN means "I do not have that sensor" and travels as null, with the key
  // present. Never as the NaN token, which the backend rejects with 400.
  Reading l;
  testReading(l);

  const size_t n = buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"npk_n\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"soil_temp\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"image_b64\":null"));
  TEST_ASSERT_NULL(strstr(buf, "NaN"));
  // And whatever was measured must be there.
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"air_temp\":27.4"));
}

void test_readings_does_not_carry_plant_id(void) {
  // The node never sends plant_id. If it did, the backend would answer
  // 409 PLANT_ID_UNEXPECTED and write nothing.
  Reading l;
  testReading(l);
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NULL(strstr(buf, "plant_id"));
  TEST_ASSERT_NULL(strstr(buf, "plant_name"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"device_id\":\"esp32-x\""));
}

void test_readings_light_carries_value_and_unit(void) {
  // Light is NOT called light_lux and does not travel without a unit. The
  // kit's LDR gives a relative level via the ADC, not lux.
  Reading l;
  testReading(l);
  l.light_value = 812.0f;
  l.light_unit  = "relative";

  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_value\":812"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_unit\":\"relative\""));
  TEST_ASSERT_NULL(strstr(buf, "light_lux"));
}

void test_readings_without_light_sends_null_value_and_unit(void) {
  // This is exactly the kit's LDR case described by the server contract: it
  // cannot separate natural from artificial light, so it sends all four keys,
  // present and null, never omitted.
  Reading l;
  testReading(l);                       // no light sensor
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_value\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_unit\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_natural\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_artificial\":null"));
}

void test_readings_light_breakdown_natural_artificial(void) {
  // The real-world example: the camera photometer CAN separate natural from
  // artificial light because it controls the source.
  Reading l;
  testReading(l);
  l.light_value      = 62.5f;
  l.light_unit       = "luma";
  l.light_natural     = 40.0f;
  l.light_artificial  = 22.5f;

  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_value\":62.5"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_unit\":\"luma\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_natural\":40"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_artificial\":22.5"));
}

void test_readings_light_unit_luma_is_accepted(void) {
  // Second place the closed list of units is used (buildReadings, not just
  // buildCapabilities): 'luma' must pass here too.
  Reading l;
  testReading(l);
  l.light_value = 10.0f;
  l.light_unit  = "luma";
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_unit\":\"luma\""));
}

void test_readings_light_without_unit_is_not_built(void) {
  // Sending a light number without saying which scale it is on poisons the
  // thresholds and cannot be fixed retroactively: better not to send the reading.
  Reading l;
  testReading(l);
  l.light_value = 812.0f;
  l.light_unit  = nullptr;
  TEST_ASSERT_EQUAL(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));

  l.light_unit = "candelas";                // unit outside the closed list
  TEST_ASSERT_EQUAL(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
}

void test_readings_ts_device(void) {
  // `ts_device` is informative, not authoritative. The time axis is the
  // server's received_at.
  Reading l;
  testReading(l);
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ts_device\":1752600000"));
  TEST_ASSERT_NULL(strstr(buf, "\"ts\":"));

  // A node with no clock time (no RTC and no NTP) sends null, which is allowed.
  l.ts_device = 0;
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ts_device\":null"));
}

void test_readings_without_reading_id_is_not_built(void) {
  // The contract makes it mandatory and builds all idempotency on it. Without
  // it, the backend answers 400 and a retry would duplicate the row.
  Reading l;
  initialize(l);
  l.air_temp = 21.0f;
  TEST_ASSERT_EQUAL(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
}

void test_reading_id_rejected_if_it_does_not_fit(void) {
  // A truncated UUID would break deduplication: it is rejected whole.
  Reading l;
  initialize(l);
  TEST_ASSERT_FALSE(setReadingId(
      l, "9f2c1d84-3b7a-4e51-9c0d-2f6a8b1e4d33-y-mas-cola-todavia"));
  TEST_ASSERT_EQUAL_STRING("", l.reading_id);
  TEST_ASSERT_FALSE(setReadingId(l, ""));
  TEST_ASSERT_FALSE(setReadingId(l, nullptr));
}

void test_readings_reading_id_travels_and_is_reused(void) {
  // The same reading_id on every retry of the SAME reading. This is what turns
  // "the backend saved it but the response was lost" into a duplicate instead
  // of a false row.
  Reading l;
  testReading(l);

  char firstAttempt[1024], retry[1024];
  TEST_ASSERT_GREATER_THAN(0,
    buildReadings(firstAttempt, sizeof(firstAttempt), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(firstAttempt,
    "\"reading_id\":\"9f2c1d84-3b7a-4e51-9c0d-2f6a8b1e4d33\""));

  // The POST is lost on weak WiFi and the node retries the same reading.
  TEST_ASSERT_GREATER_THAN(0,
    buildReadings(retry, sizeof(retry), "esp32-x", l, nullptr, false));
  TEST_ASSERT_EQUAL_STRING(firstAttempt, retry);

  // The NEXT reading carries a different id: they are not deduplicated against each other.
  Reading other;
  initialize(other);
  TEST_ASSERT_TRUE(setReadingId(other, "11111111-2222-4333-8444-555555555555"));
  other.ts_device = 1752600900u;
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", other, nullptr, false));
  TEST_ASSERT_NULL(strstr(buf, "9f2c1d84-3b7a-4e51-9c0d-2f6a8b1e4d33"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"reading_id\":\"11111111-2222-4333-8444-555555555555\""));
}

void test_readings_with_image(void) {
  Reading l;
  testReading(l);
  const size_t n = buildReadings(buf, sizeof(buf), "esp32-x", l,
                                     "/9j/4AAQSkZJRgABAQAA", false);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"image_b64\":\"/9j/4AAQSkZJRgABAQAA\""));
}

void test_readings_light_on_during_capture(void) {
  // A new field, ALWAYS present (never optional), a sibling of image_b64 and
  // not inside `reading` — it is not a sensor measurement, it is data about
  // the capture itself.
  Reading l;
  testReading(l);
  TEST_ASSERT_GREATER_THAN(0,
      buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, true));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_on_during_capture\":true"));

  // Sibling of image_b64: outside the brace that closes `reading`.
  const char* closingReading = strstr(buf, "}");
  const char* newPassword    = strstr(buf, "\"light_on_during_capture\"");
  TEST_ASSERT_NOT_NULL(closingReading);
  TEST_ASSERT_NOT_NULL(newPassword);
  TEST_ASSERT_TRUE(newPassword > closingReading);

  TEST_ASSERT_GREATER_THAN(0,
      buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_on_during_capture\":false"));
}

void test_readings_light_raw_natural_artificial(void) {
  // Raw camera photometer values: the node no longer normalizes.
  Reading l;
  testReading(l);
  l.light_unit = "luma";
  l.light_raw_natural = 47.2f;
  l.light_raw_artificial = 16.8f;
  TEST_ASSERT_GREATER_THAN(0,
      buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_raw_natural\":47.2"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_raw_artificial\":16.8"));
}

void test_readings_light_raw_missing_is_null(void) {
  Reading l;
  testReading(l);   // no light_raw_natural/artificial: they stay NAN
  TEST_ASSERT_GREATER_THAN(0,
      buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_raw_natural\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_raw_artificial\":null"));
}

void test_ack(void) {
  const size_t n = buildAck(buf, sizeof(buf), "esp32-x", "d7f3-uuid",
                                true, "ok", 25040);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"decision_id\":\"d7f3-uuid\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"executed\":true"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"duration_ms\":25040"));
}

void test_ack_with_verification(void) {
  const size_t n = buildAckWithVerification(buf, sizeof(buf), "esp32-x",
      "d7f3-uuid", true, "ok", 10040, true, 41.2f, 63.8f, false);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"luma_before\":41.2"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"luma_after\":63.8"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_saturated_after\":false"));
}

void test_ack_without_verification_is_the_basic_ack(void) {
  // No measurement (camera unavailable): the three keys are NOT added.
  const size_t n = buildAckWithVerification(buf, sizeof(buf), "esp32-x",
      "d7f3-uuid", true, "ok", 5000, false, NAN, NAN, false);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NULL(strstr(buf, "luma_before"));
  TEST_ASSERT_NULL(strstr(buf, "luma_after"));
  TEST_ASSERT_NULL(strstr(buf, "light_saturated_after"));
}

// --- Capabilities -----------------------------------------------------
void test_capabilities(void) {
  const SensorInfo sensors[] = {
    { "air_temp_hum", "AHT20", true, nullptr },
    { "light", "LDR", true, "relative" },
  };
  const ArmInfo arms[] = {
    { "valve", "PCF8574:CH0", true },
  };
  const size_t n = buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0",
                                         sensors, 2, arms, 1);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"model\":\"AHT20\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"channel\":\"PCF8574:CH0\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"fw_version\":\"0.1.0\""));
  // The unit is mandatory in `light` and ignored elsewhere.
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"unit\":\"relative\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"arms\""));
}

void test_capabilities_light_without_unit_is_rejected(void) {
  // Without a unit declared here, /readings would return 422 forever: the
  // inconsistent self-test never leaves the node.
  const SensorInfo sensors[] = { { "light", "LDR", true, nullptr } };
  TEST_ASSERT_EQUAL(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0",
                                             sensors, 1, nullptr, 0));
  const SensorInfo invented[] = { { "light", "LDR", true, "candelas" } };
  TEST_ASSERT_EQUAL(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0",
                                             invented, 1, nullptr, 0));
}

void test_capabilities_light_unit_luma_is_valid(void) {
  // The product node's camera photometer declares 'luma', not
  // 'relative': the closed list of units must accept it.
  const SensorInfo sensors[] = { { "light", "camera_ov3660_luma", true, "luma" } };
  const size_t n = buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0",
                                         sensors, 1, nullptr, 0);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"unit\":\"luma\""));
}

void test_capabilities_with_nothing(void) {
  // A freshly assembled node, with no sensors or arms: it must still be
  // valid JSON with empty arrays, not a half-built message.
  const size_t n = buildCapabilities(buf, sizeof(buf), "esp32-x", nullptr,
                                         nullptr, 0, nullptr, 0);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"sensors\":[]"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"arms\":[]"));
}

// ---------------------------------------------------------------------------
// MQTT topics — keyed by device_id
// ---------------------------------------------------------------------------
void test_topics(void) {
  char t[64];
  TEST_ASSERT_GREATER_THAN(0, topicCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/cmd", t);
  TEST_ASSERT_GREATER_THAN(0, topicAck(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/ack", t);
}

void test_topic_without_device_id(void) {
  // Without a device_id the node would subscribe to "jardinero//cmd" and
  // receive orders that are not its own. It is rejected.
  char t[64];
  TEST_ASSERT_EQUAL(0, topicCmd(t, sizeof(t), ""));
  TEST_ASSERT_EQUAL(0, topicCmd(t, sizeof(t), nullptr));
  TEST_ASSERT_EQUAL(0, topicAck(t, sizeof(t), ""));
}

void test_topic_short_buffer(void) {
  char t[8];
  TEST_ASSERT_EQUAL(0, topicCmd(t, sizeof(t), "esp32-a1b2c3d4e5f6"));
}

// ---------------------------------------------------------------------------
// /hello response — the four branches
// ---------------------------------------------------------------------------
void test_hello_branch_a_invalid_brand(void) {
  // (a) 403: not from this brand. Terminal state — the brand_key lives in
  // secrets.h and will not change by itself. It is a VALID response, not a
  // parse error.
  const char* json =
    "{\"error\":\"Device not recognized\",\"code\":\"BRAND_INVALID\"}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::INVALID_BRAND, r.branch);
  TEST_ASSERT_EQUAL_STRING("BRAND_INVALID", r.code);
  TEST_ASSERT_EQUAL_STRING("", r.device_token);
}

void test_hello_branch_b_unpaired_is_not_a_rejection(void) {
  // (b) The state of EVERY freshly flashed kit: valid brand, no plant yet.
  // The node does not stop; it sleeps retry_after_s and calls again. Mistaking
  // this for a rejection would leave every node dead on its first boot.
  const char* json =
    "{\"recognized\":true,\"paired\":false,\"retry_after_s\":300}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::UNPAIRED, r.branch);
  TEST_ASSERT_NOT_EQUAL(HelloBranch::INVALID_BRAND, r.branch);
  TEST_ASSERT_NOT_EQUAL(HelloBranch::ERROR_BACKEND, r.branch);
  TEST_ASSERT_EQUAL_UINT16(300, r.retry_after_s);
  TEST_ASSERT_EQUAL_STRING("", r.device_token);
}

void test_hello_branch_b_without_retry_after_uses_a_safe_value(void) {
  // If the backend forgets the field, the node must not end up with 0 and call
  // again without pause: it would hammer the API.
  const char* json = "{\"recognized\":true,\"paired\":false}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::UNPAIRED, r.branch);
  TEST_ASSERT_EQUAL_UINT16(300, r.retry_after_s);
}

void test_hello_branch_b_absurd_retry_after_is_rejected(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":false,\"retry_after_s\":0}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE,
                    parseHelloResponse(json, strlen(json), r));
}

void test_hello_branch_b_never_accepts_a_token(void) {
  // Without a valid pairing_code, /hello hands out nothing. A body with
  // paired:false that carries a token is malformed; the token is NOT stored.
  const char* json =
    "{\"recognized\":true,\"paired\":false,\"retry_after_s\":60,"
    "\"device_token\":\"dt_colado\"}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::UNPAIRED, r.branch);
  TEST_ASSERT_EQUAL_STRING("", r.device_token);
}

void test_hello_branch_c_paired(void) {
  // (c) Normal boot: the token is already in NVS and the backend does not resend it.
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"next_interval_min\":30}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::PAIRED, r.branch);
  TEST_ASSERT_EQUAL_UINT16(30, r.next_interval_min);
  TEST_ASSERT_EQUAL_STRING("", r.device_token);
}

void test_hello_branch_d_token_delivered(void) {
  // (d) Redeeming the pairing_code: the only circumstance in which /hello hands out
  // a device_token.
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"device_token\":\"dt_abc123\","
    "\"next_interval_min\":30}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::TOKEN_DELIVERED, r.branch);
  TEST_ASSERT_EQUAL_STRING("dt_abc123", r.device_token);
  TEST_ASSERT_EQUAL_UINT16(30, r.next_interval_min);
}

void test_hello_does_not_extract_plant_data(void) {
  // The node neither knows nor needs plant_id/plant_name. If an old backend
  // sends them, they are ignored: there is nowhere to store them and the branch comes out the same.
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"plant_id\":\"uuid-1\","
    "\"plant_name\":\"habanero tree\",\"next_interval_min\":30}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::PAIRED, r.branch);
  TEST_ASSERT_EQUAL_STRING("", r.device_token);
  TEST_ASSERT_EQUAL_STRING("", r.code);
  TEST_ASSERT_EQUAL_UINT16(30, r.next_interval_min);
}

void test_hello_other_error_is_not_invalid_brand(void) {
  // An expired pairing_code is final, but it is NOT "this node is not from the
  // brand": the user asks for another code and the node stays alive. Putting it in
  // branch (a) would leave it in a terminal state forever.
  const char* json =
    "{\"error\":\"Expired code\",\"code\":\"PAIRING_CODE_INVALID\"}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::ERROR_BACKEND, r.branch);
  TEST_ASSERT_EQUAL_STRING("PAIRING_CODE_INVALID", r.code);
}

void test_hello_without_paired_is_missing_field(void) {
  // Without `paired`, (b) cannot be told apart from (c). It does not guess.
  const char* json = "{\"recognized\":true,\"next_interval_min\":30}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseHelloResponse(json, strlen(json), r));
}

void test_hello_recognized_false_is_rejection(void) {
  const char* json = "{\"recognized\":false}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(HelloBranch::INVALID_BRAND, r.branch);
}

void test_hello_broken_response(void) {
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseHelloResponse("{roto", 5, r));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseHelloResponse("", 0, r));
  const char* list = "[1,2]";
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseHelloResponse(list, strlen(list), r));
}

void test_interval(void) {
  const char* json = "{\"ack\":true,\"duplicate\":false,\"next_interval_min\":30}";
  uint16_t m = 0;
  TEST_ASSERT_EQUAL(Result::OK, parseInterval(json, strlen(json), m));
  TEST_ASSERT_EQUAL_UINT16(30, m);
}

void test_interval_zero_is_rejected(void) {
  // An interval of 0 would leave the node measuring nonstop.
  const char* json = "{\"next_interval_min\":0}";
  uint16_t m = 99;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseInterval(json, strlen(json), m));
  TEST_ASSERT_EQUAL_UINT16(0, m);
}

void test_interval_excessive_is_rejected(void) {
  const char* json = "{\"next_interval_min\":5000}";
  uint16_t m = 0;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseInterval(json, strlen(json), m));
}

// ---------------------------------------------------------------------------
// Round trip: can we read back what we build?
// ---------------------------------------------------------------------------
void test_order_round_trip(void) {
  // Simulates what the backend would publish on jardinero/{device_id}/cmd.
  const char* json =
    "{\"decision_id\":\"550e8400-e29b-41d4-a716-446655440000\",\"arm\":\"canopy\","
    "\"action\":\"down\",\"value\":1,\"unit\":\"s\"}";
  Order o;
  const Result r = parseOrder(json, strlen(json), o);
  TEST_ASSERT_EQUAL(Result::OK, r);

  // And the ACK we send back carries the SAME decision_id and a `result` from
  // the closed vocabulary.
  const size_t n = buildAck(buf, sizeof(buf), "esp32-x", o.decision_id,
                                true, resultAck(r), 1200);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"decision_id\":\"550e8400-e29b-41d4-a716-446655440000\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"result\":\"ok\""));
}

void test_order_round_trip_unsupported(void) {
  // An order invented by the LLM is answered, not executed: the backend sees
  // "unsupported" and knows that arm does not exist on this node.
  const char* json =
    "{\"decision_id\":\"d7f3-uuid\",\"arm\":\"teleport\",\"action\":\"engage\","
    "\"value\":1}";
  Order o;
  const Result r = parseOrder(json, strlen(json), o);
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, r);

  const size_t n = buildAck(buf, sizeof(buf), "esp32-x", "d7f3-uuid",
                                false, resultAck(r), 0);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"executed\":false"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"result\":\"unsupported\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"duration_ms\":0"));
}

void test_result_names(void) {
  TEST_ASSERT_EQUAL_STRING("ok", name(Result::OK));
  TEST_ASSERT_EQUAL_STRING("valor_fuera_de_rango", name(Result::VALUE_OUT_OF_RANGE));
  TEST_ASSERT_EQUAL_STRING("no_soportado", name(Result::NOT_SUPPORTED));
}

void test_ack_result_speaks_the_backend_vocabulary(void) {
  // result ∈ ok · timeout · not_installed · unsupported · error. The
  // internal firmware codes do not go out over MQTT.
  TEST_ASSERT_EQUAL_STRING("ok", resultAck(Result::OK));
  TEST_ASSERT_EQUAL_STRING("unsupported", resultAck(Result::NOT_SUPPORTED));
  TEST_ASSERT_EQUAL_STRING("error", resultAck(Result::INVALID_JSON));
  TEST_ASSERT_EQUAL_STRING("error", resultAck(Result::VALUE_OUT_OF_RANGE));
  TEST_ASSERT_EQUAL_STRING("error", resultAck(Result::STRING_TOO_LONG));
}

// ---------------------------------------------------------------------------
// /hello gains six keys
// ---------------------------------------------------------------------------
void test_parseHelloResponse_uncalibrated_uses_defaults(void) {
  // A paired node that is not calibrated yet: light_exposure/gain are
  // absent (uncalibrated), but brightness and camera_profile ALWAYS have a
  // value — they do not depend on calibration.
  const char* json = "{\"recognized\":true,\"paired\":true,\"next_interval_min\":30}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_FALSE(r.light_exposure_present);
  TEST_ASSERT_EQUAL_UINT8(60, r.light_brightness);
  TEST_ASSERT_EQUAL(3, r.camera_profile.discard_frames);
  TEST_ASSERT_EQUAL(0, r.camera_profile.wb_mode);
  TEST_ASSERT_EQUAL(0, r.camera_profile.saturation);
  TEST_ASSERT_EQUAL(12, r.camera_profile.jpeg_quality);
  TEST_ASSERT_EQUAL_STRING("SVGA", r.camera_profile.frame_size);
  TEST_ASSERT_FALSE(r.firmware_update.exists);
}

void test_parseHelloResponse_with_light_exposure_and_gain(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"next_interval_min\":30,"
    "\"light_exposure\":100,\"light_gain\":0,\"light_brightness\":75}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_TRUE(r.light_exposure_present);
  TEST_ASSERT_EQUAL(100, r.light_exposure);
  TEST_ASSERT_EQUAL(0, r.light_gain);
  TEST_ASSERT_EQUAL_UINT8(75, r.light_brightness);
}

void test_parseHelloResponse_exposure_without_gain_is_missing_field(void) {
  // Atomic: either both, or neither.
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"light_exposure\":100}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseHelloResponse(json, strlen(json), r));
}

void test_parseHelloResponse_light_brightness_out_of_range(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"light_brightness\":5}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE,
                    parseHelloResponse(json, strlen(json), r));
}

void test_parseHelloResponse_with_camera_profile(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":true,"
    "\"camera_profile\":{\"discard_frames\":5,\"wb_mode\":2,\"saturation\":-1,"
    "\"jpeg_quality\":20,\"frame_size\":\"VGA\"}}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(5, r.camera_profile.discard_frames);
  TEST_ASSERT_EQUAL(2, r.camera_profile.wb_mode);
  TEST_ASSERT_EQUAL(-1, r.camera_profile.saturation);
  TEST_ASSERT_EQUAL(20, r.camera_profile.jpeg_quality);
  TEST_ASSERT_EQUAL_STRING("VGA", r.camera_profile.frame_size);
}

void test_parseHelloResponse_partial_camera_profile_keeps_defaults(void) {
  // A key missing INSIDE the object is not an error: it keeps its default.
  const char* json =
    "{\"recognized\":true,\"paired\":true,"
    "\"camera_profile\":{\"jpeg_quality\":30}}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL(30, r.camera_profile.jpeg_quality);
  TEST_ASSERT_EQUAL(3, r.camera_profile.discard_frames);   // default untouched
  TEST_ASSERT_EQUAL_STRING("SVGA", r.camera_profile.frame_size);
}

void test_parseHelloResponse_camera_profile_invalid_frame_size(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":true,"
    "\"camera_profile\":{\"frame_size\":\"4K\"}}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE,
                    parseHelloResponse(json, strlen(json), r));
}

void test_parseHelloResponse_with_firmware_update(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"firmware_update\":"
    "{\"version\":\"0.2.1\",\"url\":\"https://your-server.example.com/api/firmware/0.2.1.bin\","
    "\"sha256\":\"3f2a000000000000000000000000000000000000000000000000000000000064\"}}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_TRUE(r.firmware_update.exists);
  TEST_ASSERT_EQUAL_STRING("0.2.1", r.firmware_update.version);
  TEST_ASSERT_EQUAL_STRING("https://your-server.example.com/api/firmware/0.2.1.bin",
                           r.firmware_update.url);
}

void test_parseHelloResponse_null_firmware_update_means_no_update(void) {
  const char* json =
    "{\"recognized\":true,\"paired\":true,\"firmware_update\":null}";
  HelloResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(json, strlen(json), r));
  TEST_ASSERT_FALSE(r.firmware_update.exists);
}

// ---------------------------------------------------------------------------
// /readings response — exactly 8 keys
// ---------------------------------------------------------------------------
void test_parseReadingsResponse_complete(void) {
  const char* json =
    "{\"ack\":true,\"duplicate\":false,\"next_interval_min\":30,"
    "\"light_exposure\":100,\"light_gain\":0,\"light_brightness\":60,"
    "\"camera_profile\":{\"discard_frames\":3,\"wb_mode\":0,\"saturation\":0,"
    "\"jpeg_quality\":12,\"frame_size\":\"SVGA\"},\"firmware_update\":null}";
  ReadingsResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseReadingsResponse(json, strlen(json), r));
  TEST_ASSERT_TRUE(r.ack);
  TEST_ASSERT_FALSE(r.duplicate);
  TEST_ASSERT_EQUAL_UINT16(30, r.next_interval_min);
  TEST_ASSERT_TRUE(r.light_exposure_present);
  TEST_ASSERT_EQUAL(100, r.light_exposure);
  TEST_ASSERT_EQUAL_UINT8(60, r.light_brightness);
  TEST_ASSERT_FALSE(r.firmware_update.exists);
}

void test_parseReadingsResponse_without_ack_is_missing_field(void) {
  const char* json = "{\"duplicate\":false}";
  ReadingsResponse r;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseReadingsResponse(json, strlen(json), r));
}

// ---------------------------------------------------------------------------
// Additional topics — same pattern as topicCmd()/topicAck()
// ---------------------------------------------------------------------------
void test_topicPhotometerCmd_topicPhotoCmd_topicOtaCmd_topicOtaAck_correct_shape(void) {
  char t[64];
  TEST_ASSERT_GREATER_THAN(0, topicPhotometerCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/photometer_cmd", t);

  TEST_ASSERT_GREATER_THAN(0, topicPhotoCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/photo_cmd", t);

  TEST_ASSERT_GREATER_THAN(0, topicOtaCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/ota_cmd", t);

  TEST_ASSERT_GREATER_THAN(0, topicOtaAck(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/ota_ack", t);

  TEST_ASSERT_EQUAL(0, topicPhotometerCmd(t, sizeof(t), ""));
  TEST_ASSERT_EQUAL(0, topicOtaCmd(t, sizeof(t), nullptr));
}

// ---------------------------------------------------------------------------
// Photometer — order and result
// ---------------------------------------------------------------------------
void test_parsePhotometerCommand_strong_sweep_ok(void) {
  const char* json = "{\"kind\":\"sweep_fuerte\",\"request_id\":\"b2b1b8b0-uuid\"}";
  PhotometerCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parsePhotometerCommand(json, strlen(json), c));
  TEST_ASSERT_EQUAL_STRING("sweep_fuerte", c.kind);
  TEST_ASSERT_EQUAL_STRING("b2b1b8b0-uuid", c.request_id);
}

void test_parsePhotometerCommand_measure_now_ok(void) {
  const char* json = "{\"kind\":\"medir_ahora\",\"request_id\":\"9e21-uuid\"}";
  PhotometerCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parsePhotometerCommand(json, strlen(json), c));
  TEST_ASSERT_EQUAL_STRING("medir_ahora", c.kind);
}

void test_parsePhotometerCommand_unknown_kind_rejects(void) {
  // The node does not guess: a kind outside the list is NOT_SUPPORTED, just like
  // an unknown arm/action in parseOrder().
  const char* json = "{\"kind\":\"sweep_turbo\",\"request_id\":\"x\"}";
  PhotometerCommand c;
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, parsePhotometerCommand(json, strlen(json), c));
}

void test_buildPhotometerSweepResult_24_cells(void) {
  SweepCell cells[24];
  int idx = 0;
  const int exposures[] = { 10, 50, 100, 200, 400, 800 };
  const int gains[]    = { 0, 8, 16, 30 };
  for (int g : gains) {
    for (int e : exposures) {
      cells[idx] = { e, g, (float)(e / 4), 0.0f };
      idx++;
    }
  }
  TEST_ASSERT_EQUAL(24, idx);

  const size_t n = buildPhotometerSweepResult(buf, sizeof(buf),
      "sweep_fuerte", "esp32-a1b2c3d4", "b2b1b8b0-uuid", cells, 24);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"sweep_fuerte\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"grid\":["));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"exposure\":800"));
}

void test_buildPhotometerSweepResult_unmeasured_cell_is_null(void) {
  // Sentinel from the light-measurement code: never NaN, an explicit 100.0 in pct_saturated.
  SweepCell cells[1] = { { 800, 30, NAN, 100.0f } };
  const size_t n = buildPhotometerSweepResult(buf, sizeof(buf),
      "sweep_debil", "esp32-x", "req-1", cells, 1);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"avg\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"pct_saturado\":100"));
  TEST_ASSERT_NULL(strstr(buf, "NaN"));
}

void test_buildPhotometerMeasurementResult_ok(void) {
  const size_t n = buildPhotometerMeasurementResult(buf, sizeof(buf),
      "esp32-a1b2c3d4", "9e21-uuid", 47.2f, 16.8f, true);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"medir_ahora\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"raw_natural\":47.2"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"raw_artificial\":16.8"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"valida\":true"));
}

void test_buildDeviceError_light_busy(void) {
  const size_t n = buildDeviceError(buf, sizeof(buf), "sweep_fuerte",
      "esp32-a1b2c3d4", "b2b1b8b0-uuid", "light_busy");
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"error\":\"light_busy\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"sweep_fuerte\""));
}

void test_buildDeviceError_without_kind(void) {
  // The photo result does not carry `kind`.
  const size_t n = buildDeviceError(buf, sizeof(buf), nullptr,
      "esp32-x", "c4a1-uuid", "camera_unavailable");
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NULL(strstr(buf, "\"kind\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"error\":\"camera_unavailable\""));
}

void test_parsePhotometerResponse_sweep(void) {
  const char* json = "{\"ack\":true,\"status\":\"esperando_debil\",\"chosen\":null}";
  PhotometerResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parsePhotometerResponse(json, strlen(json), r));
  TEST_ASSERT_TRUE(r.ack);
  TEST_ASSERT_EQUAL_STRING("esperando_debil", r.status);
}

void test_parsePhotometerResponse_measure_now_without_status(void) {
  const char* json = "{\"ack\":true}";
  PhotometerResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parsePhotometerResponse(json, strlen(json), r));
  TEST_ASSERT_TRUE(r.ack);
  TEST_ASSERT_EQUAL_STRING("", r.status);
}

// ---------------------------------------------------------------------------
// "Read now" — read_cmd
// ---------------------------------------------------------------------------
void test_parseReadCommand_ok(void) {
  const char* json = "{\"request_id\":\"9b2f6c1e-3a4d-4e5f-8a6b-0c1d2e3f4a5b\"}";
  ReadCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parseReadCommand(json, strlen(json), c));
  TEST_ASSERT_EQUAL_STRING("9b2f6c1e-3a4d-4e5f-8a6b-0c1d2e3f4a5b", c.request_id);
}

void test_parseReadCommand_rejects_without_touching_output(void) {
  ReadCommand c;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseReadCommand("", 0, c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseReadCommand("{roto", 5, c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseReadCommand("[1]", 3, c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseReadCommand(nullptr, 0, c));
  const char* missing = "{\"otro\":1}";
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseReadCommand(missing, strlen(missing), c));
  const char* num = "{\"request_id\":42}";
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseReadCommand(num, strlen(num), c));
  TEST_ASSERT_EQUAL('\0', c.request_id[0]);
}

void test_parseReadCommand_wrong_shape_rejects(void) {
  ReadCommand c;
  const char* bad[] = {
    "{\"request_id\":\"\"}",
    "{\"request_id\":\"c4a1-uuid\"}",
    "{\"request_id\":\"9b2f6c1e-3a4d-1e5f-8a6b-0c1d2e3f4a5b\"}",   // version 1
    "{\"request_id\":\"9b2f6c1e-3a4d-4e5f-0a6b-0c1d2e3f4a5b\"}",   // variant 0
    "{\"request_id\":\"9b2f6c1e3a4d4e5f8a6b0c1d2e3f4a5b\"}",       // no hyphens
    "{\"request_id\":\"9b2f6c1e-3a4d-4e5f-8a6b-0c1d2e3f4a5z\"}",   // not hex
    "{\"request_id\":\"9b2f6c1e-3a4d-4e5f-8a6b-0c1d2e3f4a5b0\"}",  // 37 characters
  };
  for (const char* m : bad) {
    TEST_ASSERT_NOT_EQUAL(Result::OK, parseReadCommand(m, strlen(m), c));
    TEST_ASSERT_EQUAL('\0', c.request_id[0]);
  }
}

void test_parseReadCommand_too_long_rejects(void) {
  char large[400];
  memset(large, 'a', sizeof(large));
  memcpy(large, "{\"request_id\":\"", 15);
  memcpy(large + 380, "\"}", 3);
  ReadCommand c;
  TEST_ASSERT_NOT_EQUAL(Result::OK, parseReadCommand(large, 382, c));
  TEST_ASSERT_EQUAL('\0', c.request_id[0]);
}

void test_isUuidV4_uppercase_ok(void) {
  TEST_ASSERT_TRUE(isUuidV4("9B2F6C1E-3A4D-4E5F-BA6B-0C1D2E3F4A5B"));
  TEST_ASSERT_FALSE(isUuidV4(nullptr));
}

void test_buildReadings_with_request_id(void) {
  Reading l; initialize(l);
  setReadingId(l, "9f2c0000-0000-4000-8000-000000000001");
  char buf[1024];
  const char* rid = "9b2f6c1e-3a4d-4e5f-8a6b-0c1d2e3f4a5b";
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false, rid));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"request_id\":\"9b2f6c1e-3a4d-4e5f-8a6b-0c1d2e3f4a5b\""));
  // Without request_id the body does not carry it (periodic reading untouched).
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false));
  TEST_ASSERT_NULL(strstr(buf, "request_id"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"image_b64\":null"));
}

void test_topicReadCmd_correct_shape(void) {
  char t[64];
  TEST_ASSERT_GREATER_THAN(0, topicReadCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/read_cmd", t);
  TEST_ASSERT_EQUAL(0, topicReadCmd(t, 5, "esp32-a1b2c3d4"));
}

// ---------------------------------------------------------------------------
// Photo on demand
// ---------------------------------------------------------------------------
void test_parsePhotoCommand_ok(void) {
  const char* json = "{\"request_id\":\"c4a1-uuid\"}";
  PhotoCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parsePhotoCommand(json, strlen(json), c));
  TEST_ASSERT_EQUAL_STRING("c4a1-uuid", c.request_id);
}

void test_parsePhotoCommand_invalid_json_rejects(void) {
  PhotoCommand c;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parsePhotoCommand("{roto", 5, c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parsePhotoCommand("", 0, c));

  const char* noField = "{}";
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parsePhotoCommand(noField, strlen(noField), c));
}

void test_buildPhotoResult_ok(void) {
  const size_t n = buildPhotoResult(buf, sizeof(buf), "esp32-a1b2c3d4",
      "c4a1-uuid", "/9j/4AAQSkZJRgABAQAA", false);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"image_b64\":\"/9j/4AAQSkZJRgABAQAA\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_on_during_capture\":false"));
}

void test_buildPhotoResult_with_light_on_during_capture(void) {
  const size_t n = buildPhotoResult(buf, sizeof(buf), "esp32-a1b2c3d4",
      "c4a1-uuid", nullptr, true);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"image_b64\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_on_during_capture\":true"));
}

// ---------------------------------------------------------------------------
// OTA — the command vocabulary, not the confirmation logic
// (that lives in net/ota_version.h and is tested in test_logic.cpp)
// ---------------------------------------------------------------------------
void test_parseOtaCommand_ok(void) {
  const char* json =
    "{\"version\":\"0.2.1\","
    "\"url\":\"https://your-server.example.com/api/firmware/0.2.1.bin\","
    "\"sha256\":\"3f2a000000000000000000000000000000000000000000000000000000000064\"}";
  OtaCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parseOtaCommand(json, strlen(json), c));
  TEST_ASSERT_EQUAL_STRING("0.2.1", c.version);
  TEST_ASSERT_EQUAL_STRING("https://your-server.example.com/api/firmware/0.2.1.bin", c.url);
}

void test_parseOtaCommand_invalid_sha256_length_rejects(void) {
  const char* json =
    "{\"version\":\"0.2.1\",\"url\":\"https://x/0.2.1.bin\",\"sha256\":\"short\"}";
  OtaCommand c;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOtaCommand(json, strlen(json), c));
}

void test_parseOtaCommand_url_without_https_rejects(void) {
  // A binary that is going to be flashed is never downloaded in the clear.
  const char* json =
    "{\"version\":\"0.2.1\",\"url\":\"http://x/0.2.1.bin\","
    "\"sha256\":\"3f2a000000000000000000000000000000000000000000000000000000000064\"}";
  OtaCommand c;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOtaCommand(json, strlen(json), c));
}

void test_parseOtaCommand_empty_version_rejects(void) {
  const char* json =
    "{\"version\":\"\",\"url\":\"https://x/0.2.1.bin\","
    "\"sha256\":\"3f2a000000000000000000000000000000000000000000000000000000000064\"}";
  OtaCommand c;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOtaCommand(json, strlen(json), c));
}

void test_buildOtaAck_ok(void) {
  const size_t n = buildOtaAck(buf, sizeof(buf), "esp32-a1b2c3d4",
      "0.2.1", "rejected_pending_verify");
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"version\":\"0.2.1\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"result\":\"rejected_pending_verify\""));
}

// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// The `light` order with its infrared codes
// ---------------------------------------------------------------------------
static const char* IR_ON  = "{\"protocol\":\"NEC\",\"code\":\"20DF10EF\",\"bits\":32}";
static const char* IR_OFF = "{\"protocol\":\"NEC\",\"code\":\"20DF906F\",\"bits\":32}";

static Result parseLight(const char* extra, Order& o) {
  static char json[768];
  snprintf(json, sizeof(json), "{\"decision_id\":\"d7f3-uuid\",\"arm\":\"light\",%s}", extra);
  return parseOrder(json, strlen(json), o);
}

void test_light_press_and_dim_are_supported_orders(void) {
  TEST_ASSERT_TRUE(orderSupported("light", "press"));
  TEST_ASSERT_TRUE(orderSupported("light", "dim"));
  TEST_ASSERT_FALSE(orderSupported("fan", "dim"));      // they belong to the light, not to every arm
  TEST_ASSERT_FALSE(orderSupported("valve", "press"));
  TEST_ASSERT_TRUE(orderSupported("light", "on"));      // the earlier behavior still holds
}

void test_light_on_held_carries_ir_on_and_value_zero(void) {
  char extra[400];
  snprintf(extra, sizeof(extra), "\"action\":\"on\",\"value\":0,\"unit\":\"s\",\"ir\":{\"on\":%s,\"off\":%s}", IR_ON, IR_OFF);
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
  TEST_ASSERT_EQUAL_STRING("on", o.action);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, o.value);
  TEST_ASSERT_TRUE(o.ir_on.present);
  TEST_ASSERT_EQUAL_STRING("NEC", o.ir_on.protocol);
  TEST_ASSERT_TRUE(o.ir_on.code == 0x20DF10EFULL);
  TEST_ASSERT_EQUAL_UINT16(32, o.ir_on.bits);
  TEST_ASSERT_TRUE(o.ir_off.present);
  TEST_ASSERT_TRUE(o.ir_off.code == 0x20DF906FULL);
  TEST_ASSERT_FALSE(o.ir_press.present);
  TEST_ASSERT_FALSE(o.ir_step.present);
  TEST_ASSERT_EQUAL_INT8(0, o.direction);
}

void test_light_on_with_timer_up_to_the_16_hour_ceiling(void) {
  char extra[400];
  snprintf(extra, sizeof(extra), "\"action\":\"on\",\"value\":57600,\"unit\":\"s\",\"ir\":{\"on\":%s,\"off\":%s}", IR_ON, IR_OFF);
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 57600.0f, o.value);

  snprintf(extra, sizeof(extra), "\"action\":\"on\",\"value\":57601,\"unit\":\"s\",\"ir\":{\"on\":%s,\"off\":%s}", IR_ON, IR_OFF);
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseLight(extra, o));
  TEST_ASSERT_EQUAL_STRING("", o.arm);   // safe state
}

void test_16_hour_ceiling_is_for_light_only(void) {
  // The fan keeps 3600 s and the pump drops to 300 s (arms/limits.h).
  const char* v = "{\"decision_id\":\"x\",\"arm\":\"valve\",\"action\":\"open\",\"value\":301,\"unit\":\"s\"}";
  Order o;
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOrder(v, strlen(v), o));
  const char* f = "{\"decision_id\":\"x\",\"arm\":\"fan\",\"action\":\"on\",\"value\":3600,\"unit\":\"s\"}";
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(f, strlen(f), o));
  const char* f2 = "{\"decision_id\":\"x\",\"arm\":\"fan\",\"action\":\"on\",\"value\":3601,\"unit\":\"s\"}";
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOrder(f2, strlen(f2), o));
}

void test_pump_has_its_compiled_ceiling_of_300_s(void) {
  Order o;
  const char* ok = "{\"decision_id\":\"x\",\"arm\":\"valve\",\"action\":\"open\",\"value\":300,\"unit\":\"s\"}";
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(ok, strlen(ok), o));
  const char* bad = "{\"decision_id\":\"x\",\"arm\":\"valve\",\"action\":\"open\",\"value\":3000,\"unit\":\"s\"}";
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseOrder(bad, strlen(bad), o));
  TEST_ASSERT_EQUAL_STRING("", o.arm);   // safe state
  TEST_ASSERT_EQUAL_STRING("error", resultAck(Result::VALUE_OUT_OF_RANGE));
}

void test_light_on_without_ir_on_is_error(void) {
  Order o;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight("\"action\":\"on\",\"value\":0,\"unit\":\"s\"", o));
  // and the ACK comes out as "error", not "unsupported": the arm and the action exist.
  TEST_ASSERT_EQUAL_STRING("error", resultAck(Result::MISSING_FIELD));
}

void test_light_on_timed_without_ir_off_is_error(void) {
  char extra[300];
  snprintf(extra, sizeof(extra), "\"action\":\"on\",\"value\":600,\"unit\":\"s\",\"ir\":{\"on\":%s}", IR_ON);
  Order o;
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight(extra, o));
  // Held without `off` is valid: there is nothing to switch off by itself.
  snprintf(extra, sizeof(extra), "\"action\":\"on\",\"value\":0,\"unit\":\"s\",\"ir\":{\"on\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
}

void test_light_off_requires_ir_off(void) {
  char extra[300];
  Order o;
  snprintf(extra, sizeof(extra), "\"action\":\"off\",\"value\":0,\"unit\":\"s\",\"ir\":{\"on\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight(extra, o));
  snprintf(extra, sizeof(extra), "\"action\":\"off\",\"value\":0,\"unit\":\"s\",\"ir\":{\"off\":%s}", IR_OFF);
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
  TEST_ASSERT_TRUE(o.ir_off.present);
}

void test_light_ir_with_protocol_outside_the_list_is_rejected(void) {
  Order o;
  // UNKNOWN (raw) and air conditioner codes are not emitted: the node does not invent.
  const char* extras[] = {
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"UNKNOWN\",\"code\":\"1\",\"bits\":32}}",
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"DAIKIN\",\"code\":\"1\",\"bits\":32}}",
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"nec\",\"code\":\"1\",\"bits\":32}}",   // case-sensitive
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"code\":\"1\",\"bits\":33}}",   // more bits than NEC
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"code\":\"1\",\"bits\":0}}",
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"SONY\",\"code\":\"FFFFFF\",\"bits\":20}}", // does not fit in 20 bits
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"code\":\"0x20DF10EF\",\"bits\":32}}",
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"code\":\"\",\"bits\":32}}",
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"code\":\"ZZ\",\"bits\":32}}",
    "\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"PANASONIC\",\"code\":\"11111111111111111\",\"bits\":48}}",  // 17 digits
  };
  for (const char* e : extras) {
    TEST_ASSERT_EQUAL_MESSAGE(Result::VALUE_OUT_OF_RANGE, parseLight(e, o), e);
  }
}

void test_light_ir_with_wrong_shape_is_rejected(void) {
  Order o;
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseLight("\"action\":\"on\",\"value\":0,\"ir\":\"NEC\"", o));
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseLight("\"action\":\"on\",\"value\":0,\"ir\":{\"on\":5}", o));
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseLight("\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"code\":32,\"bits\":32}}", o));
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight("\"action\":\"on\",\"value\":0,\"ir\":{\"on\":{\"protocol\":\"NEC\",\"bits\":32}}", o));
}

void test_light_ir_at_the_max_bits_panasonic(void) {
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseLight(
      "\"action\":\"press\",\"value\":0,\"button\":\"Mas brillo\",\"ir\":{\"press\":{\"protocol\":\"PANASONIC\",\"code\":\"FFFFFFFFFFFF\",\"bits\":48}}", o));
  TEST_ASSERT_TRUE(o.ir_press.code == 0xFFFFFFFFFFFFULL);
  TEST_ASSERT_EQUAL_UINT16(48, o.ir_press.bits);
}

void test_light_press_reads_button_and_ir_press(void) {
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseLight(
      "\"action\":\"press\",\"value\":0,\"unit\":\"s\",\"button\":\"M\\u00e1s brillo\",\"ir\":{\"press\":{\"protocol\":\"SAMSUNG\",\"code\":\"E0E040BF\",\"bits\":32}}", o));
  TEST_ASSERT_EQUAL_STRING("press", o.action);
  TEST_ASSERT_TRUE(o.ir_press.present);
  TEST_ASSERT_EQUAL_STRING("SAMSUNG", o.ir_press.protocol);
  TEST_ASSERT_EQUAL_STRING("M\xC3\xA1s brillo", o.button);
  TEST_ASSERT_EQUAL_UINT8(0, o.steps);

  // Without ir.press there is nothing to press.
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight("\"action\":\"press\",\"value\":0,\"button\":\"X\"", o));
}

void test_light_button_too_long_does_not_reject_the_order(void) {
  // `button` is informative: the code already comes in ir.press.
  char extra[400];
  snprintf(extra, sizeof(extra),
           "\"action\":\"press\",\"value\":0,\"button\":\"%s\",\"ir\":{\"press\":%s}",
           "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA", IR_ON);
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
  TEST_ASSERT_EQUAL_STRING("", o.button);
}

void test_light_dim_valid(void) {
  char extra[300];
  Order o;
  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"unit\":\"s\",\"direction\":\"up\",\"steps\":3,\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
  TEST_ASSERT_EQUAL_INT8(1, o.direction);
  TEST_ASSERT_EQUAL_UINT8(3, o.steps);
  TEST_ASSERT_TRUE(o.ir_step.present);

  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"direction\":\"down\",\"steps\":5,\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::OK, parseLight(extra, o));
  TEST_ASSERT_EQUAL_INT8(-1, o.direction);
  TEST_ASSERT_EQUAL_UINT8(5, o.steps);
}

void test_light_dim_out_of_range_or_without_step_is_error(void) {
  char extra[300];
  Order o;
  const char* badSteps[] = { "0", "6", "-1", "100" };
  for (const char* p : badSteps) {
    snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"direction\":\"up\",\"steps\":%s,\"ir\":{\"step\":%s}", p, IR_ON);
    TEST_ASSERT_EQUAL_MESSAGE(Result::VALUE_OUT_OF_RANGE, parseLight(extra, o), p);
  }
  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"direction\":\"up\",\"steps\":\"3\",\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseLight(extra, o));
  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"direction\":\"up\",\"steps\":2.5,\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseLight(extra, o));
  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"direction\":\"sideways\",\"steps\":2,\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseLight(extra, o));
  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"steps\":2,\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight(extra, o));
  snprintf(extra, sizeof(extra), "\"action\":\"dim\",\"value\":0,\"direction\":\"up\",\"ir\":{\"step\":%s}", IR_ON);
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight(extra, o));
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseLight("\"action\":\"dim\",\"value\":0,\"direction\":\"up\",\"steps\":2", o));
}

void test_order_for_another_arm_ignores_ir(void) {
  // `ir` is only read for `light`: a `fan` with garbage in `ir` is not rejected for that.
  const char* json = "{\"decision_id\":\"x\",\"arm\":\"fan\",\"action\":\"on\",\"value\":30,\"ir\":5}";
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(json, strlen(json), o));
  TEST_ASSERT_FALSE(o.ir_on.present);
}

void test_largest_order_in_the_contract_parses(void) {
  // `on` with 16 h, 48-bit PANASONIC in both codes (239 B of payload with
  // the real ids). It fits in the client's 512 B buffer.
  const char* json =
    "{\"decision_id\":\"123e4567-e89b-42d3-a456-426614174000\",\"arm\":\"light\",\"action\":\"on\","
    "\"value\":57600,\"unit\":\"s\",\"ir\":{\"on\":{\"protocol\":\"PANASONIC\",\"code\":\"FFFFFFFFFFFF\",\"bits\":48},"
    "\"off\":{\"protocol\":\"PANASONIC\",\"code\":\"FFFFFFFFFFFE\",\"bits\":48}}}";
  TEST_ASSERT_LESS_THAN(512u, (unsigned)strlen(json));
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(json, strlen(json), o));
  TEST_ASSERT_TRUE(o.ir_off.code == 0xFFFFFFFFFFFEULL);
}

void test_ir_hex_round_trip(void) {
  uint64_t v = 0;
  TEST_ASSERT_TRUE(parseIrHex("20df10ef", v));
  TEST_ASSERT_TRUE(v == 0x20DF10EFULL);
  char hex[MAX_HEX_IR];
  TEST_ASSERT_EQUAL(8, (int)formatIrHex(v, hex, sizeof(hex)));
  TEST_ASSERT_EQUAL_STRING("20DF10EF", hex);
  TEST_ASSERT_EQUAL(1, (int)formatIrHex(0, hex, sizeof(hex)));
  TEST_ASSERT_EQUAL_STRING("0", hex);
  TEST_ASSERT_EQUAL(16, (int)formatIrHex(0xFFFFFFFFFFFFFFFFULL, hex, sizeof(hex)));
  TEST_ASSERT_EQUAL_STRING("FFFFFFFFFFFFFFFF", hex);
  TEST_ASSERT_EQUAL(0, (int)formatIrHex(0xFFFFFFFFFFFFFFFFULL, hex, 10));   // does not fit: it does not truncate
  TEST_ASSERT_FALSE(parseIrHex("", v));
  TEST_ASSERT_FALSE(parseIrHex("0x10", v));
  TEST_ASSERT_FALSE(parseIrHex("12345678901234567", v));
  TEST_ASSERT_FALSE(parseIrHex(nullptr, v));
}

void test_ir_closed_list_of_protocols_with_their_bits(void) {
  const struct { const char* n; uint16_t b; } expected[] = {
    {"NEC",32},{"NEC_LIKE",32},{"SAMSUNG",32},{"LG",32},{"WHYNTER",32},{"SONY",20},
    {"RC5",13},{"RC6",36},{"JVC",16},{"PANASONIC",48},{"SHARP",15},{"NIKAI",24},{"DISH",16} };
  for (const auto& e : expected) {
    uint16_t m = 0;
    TEST_ASSERT_TRUE_MESSAGE(irProtocolSupported(e.n, &m), e.n);
    TEST_ASSERT_EQUAL_UINT16(e.b, m);
    TEST_ASSERT_TRUE(irCodeValid(e.n, 1, e.b));
    TEST_ASSERT_FALSE(irCodeValid(e.n, 1, (uint16_t)(e.b + 1)));
  }
  TEST_ASSERT_FALSE(irProtocolSupported("UNKNOWN"));
  TEST_ASSERT_FALSE(irProtocolSupported("DAIKIN"));
  TEST_ASSERT_FALSE(irProtocolSupported(nullptr));
}

void test_parseIrCommand_learn_ok(void) {
  const char* json = "{\"kind\":\"learn\",\"request_id\":\"123e4567-e89b-42d3-a456-426614174000\",\"timeout_s\":20}";
  IrCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parseIrCommand(json, strlen(json), c));
  TEST_ASSERT_EQUAL_STRING("learn", c.kind);
  TEST_ASSERT_EQUAL_STRING("123e4567-e89b-42d3-a456-426614174000", c.request_id);
  TEST_ASSERT_EQUAL_UINT8(20, c.timeout_s);
}

void test_parseIrCommand_timeout_missing_and_clamped(void) {
  IrCommand c;
  const char* a = "{\"kind\":\"learn\",\"request_id\":\"123e4567-e89b-42d3-a456-426614174000\"}";
  TEST_ASSERT_EQUAL(Result::OK, parseIrCommand(a, strlen(a), c));
  TEST_ASSERT_EQUAL_UINT8(20, c.timeout_s);
  const char* b = "{\"kind\":\"learn\",\"request_id\":\"123e4567-e89b-42d3-a456-426614174000\",\"timeout_s\":600}";
  TEST_ASSERT_EQUAL(Result::OK, parseIrCommand(b, strlen(b), c));
  TEST_ASSERT_EQUAL_UINT8(30, c.timeout_s);
  const char* d = "{\"kind\":\"learn\",\"request_id\":\"123e4567-e89b-42d3-a456-426614174000\",\"timeout_s\":1}";
  TEST_ASSERT_EQUAL(Result::OK, parseIrCommand(d, strlen(d), c));
  TEST_ASSERT_EQUAL_UINT8(5, c.timeout_s);
}

void test_parseIrCommand_rejects_anything_not_learn_or_not_uuid(void) {
  IrCommand c;
  const char* k = "{\"kind\":\"forget\",\"request_id\":\"123e4567-e89b-42d3-a456-426614174000\"}";
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, parseIrCommand(k, strlen(k), c));
  TEST_ASSERT_EQUAL_STRING("", c.request_id);
  const char* u = "{\"kind\":\"learn\",\"request_id\":\"no-es-un-uuid\"}";
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseIrCommand(u, strlen(u), c));
  const char* f = "{\"kind\":\"learn\"}";
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseIrCommand(f, strlen(f), c));
  const char* t = "{\"kind\":\"learn\",\"request_id\":\"123e4567-e89b-42d3-a456-426614174000\",\"timeout_s\":\"20\"}";
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, parseIrCommand(t, strlen(t), c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseIrCommand("[]", 2, c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseIrCommand(nullptr, 0, c));
}

void test_buildIrResult_ok_with_the_8_8_2_format(void) {
  const size_t n = buildIrOkResult(buf, sizeof(buf), "esp32-a1b2c3d4",
      "c4a1e567-e89b-42d3-a456-426614174000", "NEC", 0x20DF10EFULL, 32);
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"device_id\":\"esp32-a1b2c3d4\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ok\":true"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"protocol\":\"NEC\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"code\":\"20DF10EF\""));   // hex without 0x, uppercase
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"bits\":32"));
}

void test_buildIrResult_does_not_invent_codes(void) {
  // A protocol outside the list (what an UNKNOWN or an air conditioner would show)
  // is not serialized as a code: the firmware reports it as an `unsupported` error.
  TEST_ASSERT_EQUAL(0, (int)buildIrOkResult(buf, sizeof(buf), "n", "r", "UNKNOWN", 1, 32));
  TEST_ASSERT_EQUAL(0, (int)buildIrOkResult(buf, sizeof(buf), "n", "r", "NEC", 1, 40));
  TEST_ASSERT_EQUAL(0, (int)buildIrOkResult(buf, sizeof(buf), "n", "r", "NEC", 0x1FFFFFFFFULL, 32));
}

void test_buildIrResult_errors_from_the_closed_list(void) {
  for (const char* e : { "timeout", "unsupported", "receiver_error" }) {
    const size_t n = buildIrErrorResult(buf, sizeof(buf), "esp32-a1b2c3d4", "r1", e);
    TEST_ASSERT_GREATER_THAN_MESSAGE(0u, (unsigned)n, e);
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"ok\":false"));
    TEST_ASSERT_NULL(strstr(buf, "\"code\""));
  }
  TEST_ASSERT_EQUAL(0, (int)buildIrErrorResult(buf, sizeof(buf), "n", "r", "sustituida"));
  TEST_ASSERT_EQUAL(0, (int)buildIrErrorResult(buf, sizeof(buf), "n", "r", "otra cosa"));
}

void test_topicIrCmd_and_topicEvent(void) {
  char t[64];
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)topicIrCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/ir_cmd", t);
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)topicEvent(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/event", t);
  TEST_ASSERT_EQUAL(0, (int)topicEvent(t, 8, "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL(0, (int)topicIrCmd(t, sizeof(t), ""));
}

void test_arm_state_event_with_and_without_time(void) {
  size_t n = buildArmStateEvent(buf, sizeof(buf), "esp32-a1b2c3d4", "on", 1794571200u, 1794578400u);
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"event\":\"arm_state\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"arm\":\"light\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"state\":\"on\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"since\":1794571200"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"until\":1794578400"));

  // Without NTP the timestamps are OMITTED, not sent as 0.
  n = buildArmStateEvent(buf, sizeof(buf), "esp32-a1b2c3d4", "off", 0, 0);
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
  TEST_ASSERT_NULL(strstr(buf, "since"));
  TEST_ASSERT_NULL(strstr(buf, "until"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"state\":\"off\""));
}

void test_arm_state_event_until_only_with_on_and_valid_state(void) {
  buildArmStateEvent(buf, sizeof(buf), "n", "off", 1794571200u, 1794578400u);
  TEST_ASSERT_NULL(strstr(buf, "until"));
  TEST_ASSERT_EQUAL(0, (int)buildArmStateEvent(buf, sizeof(buf), "n", "encendida", 0, 0));
  TEST_ASSERT_EQUAL(0, (int)buildArmStateEvent(buf, sizeof(buf), "n", nullptr, 0, 0));
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)buildArmStateEvent(buf, sizeof(buf), "n", "unknown", 0, 0));
}

void test_boot_event_with_and_without_reason(void) {
  size_t n = buildBootEvent(buf, sizeof(buf), "esp32-a1b2c3d4", "power_on");
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"event\":\"boot\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"reason\":\"power_on\""));
  // A reason the server would reject (spaces, symbols, >40) is omitted.
  for (const char* r : { "no valido", "a;b", "", "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa" }) {
    n = buildBootEvent(buf, sizeof(buf), "esp32-a1b2c3d4", r);
    TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
    TEST_ASSERT_NULL_MESSAGE(strstr(buf, "reason"), r);
  }
  n = buildBootEvent(buf, sizeof(buf), "esp32-a1b2c3d4", nullptr);
  TEST_ASSERT_NULL(strstr(buf, "reason"));
  TEST_ASSERT_LESS_THAN(1024u, (unsigned)n);   // fits comfortably under 1 KB
}

void test_light_artificial_is_null_with_total_light_in_natural(void) {
  // The photometer sends total light in light_raw_natural and NOTHING in
  // light_raw_artificial; both always travel, the second as null.
  Reading l;
  testReading(l);
  l.light_raw_natural = 131.0f;
  l.light_raw_artificial = NAN;
  buildReadings(buf, sizeof(buf), "esp32-a1b2c3d4", l, nullptr, true);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_raw_natural\":131"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_raw_artificial\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"light_artificial\":null"));
}

void test_measure_now_result_without_breakdown(void) {
  const size_t n = buildPhotometerMeasurementResult(buf, sizeof(buf), "esp32-a1b2c3d4",
      "r1", 131.0f, NAN, true);
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"raw_natural\":131"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"raw_artificial\":null"));
}

// ---------------------------------------------------------------------------
// Intervals up to 2880, cadences, heartbeat and 2 KB sizes
// ---------------------------------------------------------------------------
void test_interval_2880_is_accepted_and_2881_rejected_in_all_three_responses(void) {
  uint16_t m = 0;
  TEST_ASSERT_EQUAL(Result::OK, parseInterval("{\"next_interval_min\":2880}", 26, m));
  TEST_ASSERT_EQUAL_UINT16(2880, m);
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseInterval("{\"next_interval_min\":2881}", 26, m));
  TEST_ASSERT_EQUAL_UINT16(0, m);
  // 1 and 1440 are still valid.
  TEST_ASSERT_EQUAL(Result::OK, parseInterval("{\"next_interval_min\":1440}", 26, m));
  TEST_ASSERT_EQUAL_UINT16(1440, m);

  HelloResponse h;
  const char* hOk = "{\"recognized\":true,\"paired\":true,\"next_interval_min\":2880}";
  TEST_ASSERT_EQUAL(Result::OK, parseHelloResponse(hOk, strlen(hOk), h));
  TEST_ASSERT_EQUAL_UINT16(2880, h.next_interval_min);
  const char* hBad = "{\"recognized\":true,\"paired\":true,\"next_interval_min\":2881}";
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseHelloResponse(hBad, strlen(hBad), h));

  ReadingsResponse r;
  const char* rOk = "{\"ack\":true,\"next_interval_min\":2880}";
  TEST_ASSERT_EQUAL(Result::OK, parseReadingsResponse(rOk, strlen(rOk), r));
  TEST_ASSERT_EQUAL_UINT16(2880, r.next_interval_min);
  const char* rBad = "{\"ack\":true,\"next_interval_min\":2881}";
  TEST_ASSERT_EQUAL(Result::VALUE_OUT_OF_RANGE, parseReadingsResponse(rBad, strlen(rBad), r));
}

void test_readings_with_cadences_reads_them(void) {
  const char* json = "{\"ack\":true,\"duplicate\":false,\"next_interval_min\":480,"
                     "\"next_read_at\":1794556800,\"next_photo_at\":1794571200}";
  ReadingsResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseReadingsResponse(json, strlen(json), r));
  TEST_ASSERT_EQUAL_UINT16(480, r.next_interval_min);
  TEST_ASSERT_EQUAL_UINT32(1794556800u, r.next_read_at);
  TEST_ASSERT_EQUAL_UINT32(1794571200u, r.next_photo_at);
}

void test_readings_without_cadences_or_with_broken_ones_leaves_them_at_zero_without_dropping_the_response(void) {
  ReadingsResponse r;
  const char* missing = "{\"ack\":true,\"next_interval_min\":30}";
  TEST_ASSERT_EQUAL(Result::OK, parseReadingsResponse(missing, strlen(missing), r));
  TEST_ASSERT_EQUAL_UINT32(0, r.next_read_at);
  TEST_ASSERT_EQUAL_UINT32(0, r.next_photo_at);
  for (const char* bad : { "\"x\"", "-5", "1.5", "null", "true", "99999999999" }) {
    char json[160];
    snprintf(json, sizeof(json), "{\"ack\":true,\"next_interval_min\":60,\"next_read_at\":%s,\"next_photo_at\":%s,"
                                 "\"light_brightness\":70}", bad, bad);
    TEST_ASSERT_EQUAL_MESSAGE(Result::OK, parseReadingsResponse(json, strlen(json), r), bad);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, r.next_read_at, bad);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, r.next_photo_at, bad);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(70, r.light_brightness, bad);   // the rest of the response is preserved
  }
}

void test_capabilities_with_cadences(void) {
  const char* json = "{\"next_interval_min\":2880,\"next_read_at\":1794571200,\"next_photo_at\":1794571200}";
  CapabilitiesResponse c;
  TEST_ASSERT_EQUAL(Result::OK, parseCapabilitiesResponse(json, strlen(json), c));
  TEST_ASSERT_EQUAL_UINT16(2880, c.next_interval_min);
  TEST_ASSERT_EQUAL_UINT32(1794571200u, c.next_read_at);
  TEST_ASSERT_EQUAL_UINT32(1794571200u, c.next_photo_at);
  // Without cadences (old server or undeclared node): only the interval.
  const char* old = "{\"next_interval_min\":30}";
  TEST_ASSERT_EQUAL(Result::OK, parseCapabilitiesResponse(old, strlen(old), c));
  TEST_ASSERT_EQUAL_UINT16(30, c.next_interval_min);
  TEST_ASSERT_EQUAL_UINT32(0, c.next_read_at);
  const char* noInterval = "{\"next_read_at\":1794571200}";
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, parseCapabilitiesResponse(noInterval, strlen(noInterval), c));
}

void test_heartbeat_event_is_only_device_id_and_event(void) {
  const size_t n = buildHeartbeatEvent(buf, sizeof(buf), "esp32-a1b2c3d4");
  TEST_ASSERT_GREATER_THAN(0u, (unsigned)n);
  TEST_ASSERT_EQUAL_STRING("{\"device_id\":\"esp32-a1b2c3d4\",\"event\":\"heartbeat\"}", buf);
  TEST_ASSERT_NULL(strstr(buf, "features"));   // the server ignores them in the heartbeat
  TEST_ASSERT_EQUAL(0, (int)buildHeartbeatEvent(buf, sizeof(buf), nullptr));
  TEST_ASSERT_EQUAL(0, (int)buildHeartbeatEvent(nullptr, 10, "esp32-x"));
  char small[20];
  TEST_ASSERT_EQUAL(0, (int)buildHeartbeatEvent(small, sizeof(small), "esp32-a1b2c3d4"));   // does not fit: it does not truncate
}

// An arm order above 512 B (the old MQTT buffer ceiling): with 2 KB it arrives
// whole and parseOrder reads it. The padding is a key the node ignores.
void test_order_over_512_bytes_parses(void) {
  char json[1400];
  int n = snprintf(json, sizeof(json),
    "{\"decision_id\":\"123e4567-e89b-42d3-a456-426614174000\",\"arm\":\"valve\",\"action\":\"open\","
    "\"value\":25,\"unit\":\"s\",\"nota\":\"");
  while (n < 900) json[n++] = 'x';
  n += snprintf(json + n, sizeof(json) - n, "\"}");
  TEST_ASSERT_GREATER_THAN(512, n);
  Order o;
  TEST_ASSERT_EQUAL(Result::OK, parseOrder(json, (size_t)n, o));
  TEST_ASSERT_EQUAL_STRING("valve", o.arm);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, o.value);
  TEST_ASSERT_EQUAL_STRING("123e4567-e89b-42d3-a456-426614174000", o.decision_id);
}

// A /readings response of ~900 B (more than the 511 usable bytes of before): light settings,
// camera profile, an update with a long URL and both cadences. It is parsed whole.
void test_readings_response_over_512_bytes_parses_whole(void) {
  char json[1800];
  char url[160] = "https://your-server.example.com/api/firmware/";
  size_t u = strlen(url);
  while (u < 110) url[u++] = 'a';
  url[u] = '\0';
  const int n = snprintf(json, sizeof(json),
    "{\"ack\":true,\"duplicate\":false,\"next_interval_min\":2880,"
    "\"next_read_at\":1794571200,\"next_photo_at\":1794571200,"
    "\"light_exposure\":100,\"light_gain\":0,\"light_brightness\":60,"
    "\"camera_profile\":{\"discard_frames\":3,\"wb_mode\":0,\"saturation\":0,\"jpeg_quality\":12,\"frame_size\":\"SVGA\"},"
    "\"firmware_update\":{\"version\":\"1.2.3-beta.4\",\"url\":\"%s\","
    "\"sha256\":\"0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef\"},"
    "\"relleno\":\"%s\"}", url, "zzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzz"
    "zzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzz");
  TEST_ASSERT_GREATER_THAN(512, n);
  ReadingsResponse r;
  TEST_ASSERT_EQUAL(Result::OK, parseReadingsResponse(json, (size_t)n, r));
  TEST_ASSERT_EQUAL_UINT16(2880, r.next_interval_min);
  TEST_ASSERT_EQUAL_UINT32(1794571200u, r.next_read_at);
  TEST_ASSERT_TRUE(r.firmware_update.exists);
  TEST_ASSERT_EQUAL_STRING("1.2.3-beta.4", r.firmware_update.version);
  TEST_ASSERT_EQUAL_UINT(110, strlen(r.firmware_update.url));
  // Truncated to 511 B (what the previous buffer did) the JSON is lost ENTIRELY: it is treated as invalid.
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseReadingsResponse(json, 511, r));
}

int main(int, char**) {
  UNITY_BEGIN();

  RUN_TEST(test_order_valid);
  RUN_TEST(test_order_without_unit_is_valid);
  RUN_TEST(test_closed_vocabulary_complete);
  RUN_TEST(test_order_broken_json);
  RUN_TEST(test_order_empty);
  RUN_TEST(test_order_not_an_object);
  RUN_TEST(test_order_without_decision_id);
  RUN_TEST(test_order_without_action);
  RUN_TEST(test_order_from_the_old_contract_is_rejected);
  RUN_TEST(test_order_unknown_arm_is_unsupported);
  RUN_TEST(test_order_unknown_action_is_unsupported);
  RUN_TEST(test_order_action_of_another_arm_is_unsupported);
  RUN_TEST(test_order_very_long_arm_is_unsupported);
  RUN_TEST(test_order_value_as_string);
  RUN_TEST(test_order_arm_as_number);
  RUN_TEST(test_order_negative_value);
  RUN_TEST(test_order_absurd_value);
  RUN_TEST(test_order_exact_limit_is_accepted);
  RUN_TEST(test_pump_has_its_compiled_ceiling_of_300_s);
  RUN_TEST(test_order_decision_id_too_long);
  RUN_TEST(test_order_unit_too_long);
  RUN_TEST(test_rejected_order_leaves_a_safe_state);

  RUN_TEST(test_extract_decision_id_from_unsupported_order);
  RUN_TEST(test_extract_decision_id_from_valid_order);
  RUN_TEST(test_extract_decision_id_broken_json);
  RUN_TEST(test_extract_decision_id_empty_or_null);
  RUN_TEST(test_extract_decision_id_not_an_object);
  RUN_TEST(test_extract_decision_id_missing);
  RUN_TEST(test_extract_decision_id_wrong_type);
  RUN_TEST(test_extract_decision_id_too_long_is_not_truncated);
  RUN_TEST(test_extract_decision_id_zero_capacity);

  RUN_TEST(test_hello_minimal);
  RUN_TEST(test_hello_with_pairing_code);
  RUN_TEST(test_hello_short_buffer);

  RUN_TEST(test_readings_missing_sensor_is_null);
  RUN_TEST(test_readings_does_not_carry_plant_id);
  RUN_TEST(test_readings_light_carries_value_and_unit);
  RUN_TEST(test_readings_without_light_sends_null_value_and_unit);
  RUN_TEST(test_readings_light_breakdown_natural_artificial);
  RUN_TEST(test_readings_light_unit_luma_is_accepted);
  RUN_TEST(test_readings_light_without_unit_is_not_built);
  RUN_TEST(test_readings_ts_device);
  RUN_TEST(test_readings_without_reading_id_is_not_built);
  RUN_TEST(test_reading_id_rejected_if_it_does_not_fit);
  RUN_TEST(test_readings_reading_id_travels_and_is_reused);
  RUN_TEST(test_readings_with_image);
  RUN_TEST(test_readings_light_on_during_capture);
  RUN_TEST(test_readings_light_raw_natural_artificial);
  RUN_TEST(test_readings_light_raw_missing_is_null);
  RUN_TEST(test_ack);
  RUN_TEST(test_ack_with_verification);
  RUN_TEST(test_ack_without_verification_is_the_basic_ack);

  RUN_TEST(test_capabilities);
  RUN_TEST(test_capabilities_light_without_unit_is_rejected);
  RUN_TEST(test_capabilities_light_unit_luma_is_valid);
  RUN_TEST(test_capabilities_with_nothing);

  RUN_TEST(test_topics);
  RUN_TEST(test_topic_without_device_id);
  RUN_TEST(test_topic_short_buffer);

  RUN_TEST(test_hello_branch_a_invalid_brand);
  RUN_TEST(test_hello_branch_b_unpaired_is_not_a_rejection);
  RUN_TEST(test_hello_branch_b_without_retry_after_uses_a_safe_value);
  RUN_TEST(test_hello_branch_b_absurd_retry_after_is_rejected);
  RUN_TEST(test_hello_branch_b_never_accepts_a_token);
  RUN_TEST(test_hello_branch_c_paired);
  RUN_TEST(test_hello_branch_d_token_delivered);
  RUN_TEST(test_hello_does_not_extract_plant_data);
  RUN_TEST(test_hello_other_error_is_not_invalid_brand);
  RUN_TEST(test_hello_without_paired_is_missing_field);
  RUN_TEST(test_hello_recognized_false_is_rejection);
  RUN_TEST(test_hello_broken_response);

  RUN_TEST(test_interval);
  RUN_TEST(test_interval_zero_is_rejected);
  RUN_TEST(test_interval_excessive_is_rejected);

  RUN_TEST(test_order_round_trip);
  RUN_TEST(test_order_round_trip_unsupported);
  RUN_TEST(test_result_names);
  RUN_TEST(test_ack_result_speaks_the_backend_vocabulary);

  RUN_TEST(test_parseHelloResponse_uncalibrated_uses_defaults);
  RUN_TEST(test_parseHelloResponse_with_light_exposure_and_gain);
  RUN_TEST(test_parseHelloResponse_exposure_without_gain_is_missing_field);
  RUN_TEST(test_parseHelloResponse_light_brightness_out_of_range);
  RUN_TEST(test_parseHelloResponse_with_camera_profile);
  RUN_TEST(test_parseHelloResponse_partial_camera_profile_keeps_defaults);
  RUN_TEST(test_parseHelloResponse_camera_profile_invalid_frame_size);
  RUN_TEST(test_parseHelloResponse_with_firmware_update);
  RUN_TEST(test_parseHelloResponse_null_firmware_update_means_no_update);

  RUN_TEST(test_parseReadingsResponse_complete);
  RUN_TEST(test_parseReadingsResponse_without_ack_is_missing_field);

  RUN_TEST(test_topicPhotometerCmd_topicPhotoCmd_topicOtaCmd_topicOtaAck_correct_shape);

  RUN_TEST(test_parsePhotometerCommand_strong_sweep_ok);
  RUN_TEST(test_parsePhotometerCommand_measure_now_ok);
  RUN_TEST(test_parsePhotometerCommand_unknown_kind_rejects);
  RUN_TEST(test_buildPhotometerSweepResult_24_cells);
  RUN_TEST(test_buildPhotometerSweepResult_unmeasured_cell_is_null);
  RUN_TEST(test_buildPhotometerMeasurementResult_ok);
  RUN_TEST(test_buildDeviceError_light_busy);
  RUN_TEST(test_buildDeviceError_without_kind);
  RUN_TEST(test_parsePhotometerResponse_sweep);
  RUN_TEST(test_parsePhotometerResponse_measure_now_without_status);

  RUN_TEST(test_parseReadCommand_ok);
  RUN_TEST(test_parseReadCommand_rejects_without_touching_output);
  RUN_TEST(test_parseReadCommand_wrong_shape_rejects);
  RUN_TEST(test_parseReadCommand_too_long_rejects);
  RUN_TEST(test_isUuidV4_uppercase_ok);
  RUN_TEST(test_buildReadings_with_request_id);
  RUN_TEST(test_topicReadCmd_correct_shape);
  RUN_TEST(test_parsePhotoCommand_ok);
  RUN_TEST(test_parsePhotoCommand_invalid_json_rejects);
  RUN_TEST(test_buildPhotoResult_ok);
  RUN_TEST(test_buildPhotoResult_with_light_on_during_capture);

  RUN_TEST(test_parseOtaCommand_ok);
  RUN_TEST(test_parseOtaCommand_invalid_sha256_length_rejects);
  RUN_TEST(test_parseOtaCommand_url_without_https_rejects);
  RUN_TEST(test_parseOtaCommand_empty_version_rejects);
  RUN_TEST(test_buildOtaAck_ok);

  RUN_TEST(test_light_press_and_dim_are_supported_orders);
  RUN_TEST(test_light_on_held_carries_ir_on_and_value_zero);
  RUN_TEST(test_light_on_with_timer_up_to_the_16_hour_ceiling);
  RUN_TEST(test_16_hour_ceiling_is_for_light_only);
  RUN_TEST(test_light_on_without_ir_on_is_error);
  RUN_TEST(test_light_on_timed_without_ir_off_is_error);
  RUN_TEST(test_light_off_requires_ir_off);
  RUN_TEST(test_light_ir_with_protocol_outside_the_list_is_rejected);
  RUN_TEST(test_light_ir_with_wrong_shape_is_rejected);
  RUN_TEST(test_light_ir_at_the_max_bits_panasonic);
  RUN_TEST(test_light_press_reads_button_and_ir_press);
  RUN_TEST(test_light_button_too_long_does_not_reject_the_order);
  RUN_TEST(test_light_dim_valid);
  RUN_TEST(test_light_dim_out_of_range_or_without_step_is_error);
  RUN_TEST(test_order_for_another_arm_ignores_ir);
  RUN_TEST(test_largest_order_in_the_contract_parses);
  RUN_TEST(test_ir_hex_round_trip);
  RUN_TEST(test_ir_closed_list_of_protocols_with_their_bits);
  RUN_TEST(test_parseIrCommand_learn_ok);
  RUN_TEST(test_parseIrCommand_timeout_missing_and_clamped);
  RUN_TEST(test_parseIrCommand_rejects_anything_not_learn_or_not_uuid);
  RUN_TEST(test_buildIrResult_ok_with_the_8_8_2_format);
  RUN_TEST(test_buildIrResult_does_not_invent_codes);
  RUN_TEST(test_buildIrResult_errors_from_the_closed_list);
  RUN_TEST(test_topicIrCmd_and_topicEvent);
  RUN_TEST(test_arm_state_event_with_and_without_time);
  RUN_TEST(test_arm_state_event_until_only_with_on_and_valid_state);
  RUN_TEST(test_boot_event_with_and_without_reason);
  RUN_TEST(test_light_artificial_is_null_with_total_light_in_natural);
  RUN_TEST(test_measure_now_result_without_breakdown);
  RUN_TEST(test_interval_2880_is_accepted_and_2881_rejected_in_all_three_responses);
  RUN_TEST(test_readings_with_cadences_reads_them);
  RUN_TEST(test_readings_without_cadences_or_with_broken_ones_leaves_them_at_zero_without_dropping_the_response);
  RUN_TEST(test_capabilities_with_cadences);
  RUN_TEST(test_heartbeat_event_is_only_device_id_and_event);
  RUN_TEST(test_order_over_512_bytes_parses);
  RUN_TEST(test_readings_response_over_512_bytes_parses_whole);

  return UNITY_END();
}
