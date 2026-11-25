// ===========================================================================
// Tests of the node's control channel -- they run on the host, no board needed:
//     pio test -e native
//
// `ctl_cmd` (selftest, config, reboot, sensor_read), the result uploaded to
// POST /api/device/ctl/result, `sensor_status` and `config_version` in /readings,
// `features` in /capabilities and the lamp parameters. The numbers (ceilings,
// lamp limits) have a twin test on the backend side.
// ===========================================================================
#include <unity.h>

#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "arms/limits.h"
#include "arms/remote_logic.h"
#include "protocol/control.h"
#include "protocol/protocol.h"

using namespace protocol;
using namespace arms;

static char buf[2048];
static const char* RID = "c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d";   // valid UUID v4

static CtlCommand parse(const char* json, Result* r = nullptr) {
  CtlCommand c;
  const Result res = parseCtlCommand(json, strlen(json), c);
  if (r) *r = res;
  return c;
}

// A `config` with the rest of the fields fixed; `body` is what follows config_version.
static CtlCommand config(const char* body, Result* r = nullptr) {
  char json[1024];
  snprintf(json, sizeof(json), "{\"request_id\":\"%s\",\"kind\":\"config\",%s}", RID, body);
  return parse(json, r);
}

// ---------------------------------------------------------------------------
// ctl_cmd: the four commands
// ---------------------------------------------------------------------------
void test_selftest_reboot_and_sensor_read_parse(void) {
  Result r;
  CtlCommand c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"selftest\"}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(KindCtl::SELFTEST, c.type);
  TEST_ASSERT_EQUAL_STRING(RID, c.request_id);

  c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"reboot\"}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(KindCtl::REBOOT, c.type);

  c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"sensor_read\",\"sensor\":\"soil_moisture\"}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(KindCtl::SENSOR_READ, c.type);
  TEST_ASSERT_EQUAL_STRING("soil_moisture", c.sensor);
}

void test_each_kind_name_is_the_contract_one(void) {
  TEST_ASSERT_EQUAL_STRING("selftest", kindName(KindCtl::SELFTEST));
  TEST_ASSERT_EQUAL_STRING("config", kindName(KindCtl::CONFIG));
  TEST_ASSERT_EQUAL_STRING("reboot", kindName(KindCtl::REBOOT));
  TEST_ASSERT_EQUAL_STRING("sensor_read", kindName(KindCtl::SENSOR_READ));
  TEST_ASSERT_EQUAL_STRING("", kindName(KindCtl::NONE));
}

void test_request_id_missing_or_not_uuid_v4_gets_no_reply(void) {
  const char* bad[] = {
    "{\"kind\":\"selftest\"}",
    "{\"request_id\":null,\"kind\":\"selftest\"}",
    "{\"request_id\":42,\"kind\":\"selftest\"}",
    "{\"request_id\":\"not-a-uuid\",\"kind\":\"selftest\"}",
    "{\"request_id\":\"c4a1e2d3-5b6f-1a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"selftest\"}",   // version 1
    "{\"request_id\":\"c4a1e2d3-5b6f-4a7b-cc9d-0e1f2a3b4c5d\",\"kind\":\"selftest\"}",   // variant c
    "{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d-x\",\"kind\":\"selftest\"}",
  };
  for (const char* j : bad) {
    Result r;
    CtlCommand c = parse(j, &r);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(Result::OK, r, j);
    TEST_ASSERT_EQUAL_STRING_MESSAGE("", c.request_id, j);
    TEST_ASSERT_EQUAL_MESSAGE(KindCtl::NONE, c.type, j);
  }
}

void test_kind_outside_the_closed_list_is_not_handled(void) {
  Result r;
  CtlCommand c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"format_flash\"}", &r);
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, r);
  TEST_ASSERT_EQUAL(KindCtl::NONE, c.type);
  c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\"}", &r);
  TEST_ASSERT_EQUAL(Result::MISSING_FIELD, r);
  TEST_ASSERT_EQUAL(KindCtl::NONE, c.type);
  c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":7}", &r);
  TEST_ASSERT_EQUAL(Result::WRONG_TYPE, r);
  c = parse("{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"SELFTEST\"}", &r);
  TEST_ASSERT_EQUAL(Result::NOT_SUPPORTED, r);   // not case-insensitive: closed vocabulary
}

void test_json_broken_empty_or_huge_is_rejected(void) {
  CtlCommand c;
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseCtlCommand(nullptr, 0, c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseCtlCommand("", 0, c));
  const char* broken = "{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"self";
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseCtlCommand(broken, strlen(broken), c));
  TEST_ASSERT_EQUAL(Result::INVALID_JSON, parseCtlCommand("[1,2]", 5, c));
  char large[1100];
  memset(large, ' ', sizeof(large));
  memcpy(large, "{\"request_id\":\"x\"}", 18);
  TEST_ASSERT_EQUAL(Result::STRING_TOO_LONG, parseCtlCommand(large, sizeof(large), c));
  TEST_ASSERT_EQUAL_STRING("", c.request_id);
}

// ---------------------------------------------------------------------------
// config: the full snapshot
// ---------------------------------------------------------------------------
void test_config_from_the_contract_is_applied_field_by_field(void) {
  Result r;
  // The example from the protocol.
  CtlCommand c = config("\"config_version\":7,\"arms\":{\"valve\":{\"max_value\":40}},"
                        "\"sensors\":{\"soil_moisture\":{\"dry_adc\":2700,\"wet_adc\":800}}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(KindCtl::CONFIG, c.type);
  TEST_ASSERT_EQUAL(7, c.config.version);
  TEST_ASSERT_EQUAL_UINT32(40, c.config.max_pump_s);
  TEST_ASSERT_EQUAL_UINT32(0, c.config.max_fan_s);   // whatever is missing takes the factory value
  TEST_ASSERT_EQUAL_UINT32(0, c.config.max_light_s);
  TEST_ASSERT_EQUAL(2700, c.config.soil_dry);
  TEST_ASSERT_EQUAL(800, c.config.soil_wet);
  TEST_ASSERT_TRUE(configValid(c.config));
}

void test_config_without_arms_or_sensors_is_all_factory_with_its_version(void) {
  Result r;
  CtlCommand c = config("\"config_version\":12", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  const NodeConfig f = factoryConfig();
  TEST_ASSERT_EQUAL(12, c.config.version);
  TEST_ASSERT_EQUAL_UINT32(f.max_pump_s, c.config.max_pump_s);
  TEST_ASSERT_EQUAL(SOIL_FACTORY_DEFAULT, c.config.soil_dry);
  TEST_ASSERT_EQUAL(SOIL_FACTORY_DEFAULT, c.config.soil_wet);
  TEST_ASSERT_EQUAL_UINT32(2000, c.config.light_wait_ms);
  TEST_ASSERT_EQUAL_UINT32(350, c.config.light_pause_ms);
  TEST_ASSERT_EQUAL_UINT32(1, c.config.light_repetitions);
}

void test_ctl_order_over_512_bytes_parses(void) {
  // With the 512 B MQTT buffer an order like this was lost silently; with 2 KB it arrives whole. It
  // carries padding spaces between keys (valid JSON) until it exceeds 700 B (its own ceiling is 1024).
  char json[1100];
  int n = snprintf(json, sizeof(json), "{\"request_id\":\"%s\",\"kind\":\"config\",\"config_version\":9,", RID);
  n += snprintf(json + n, sizeof(json) - n, "\"arms\":{\"valve\":{\"max_value\":40}}");
  while (n < 800) json[n++] = ' ';
  n += snprintf(json + n, sizeof(json) - n, "}");
  TEST_ASSERT_GREATER_THAN(512, n);
  CtlCommand c;
  TEST_ASSERT_EQUAL(Result::OK, parseCtlCommand(json, (size_t)n, c));
  TEST_ASSERT_EQUAL(KindCtl::CONFIG, c.type);
  TEST_ASSERT_EQUAL(9, c.config.version);
  TEST_ASSERT_EQUAL_UINT32(40, c.config.max_pump_s);
}

void test_config_version_zero_and_the_max_are_valid(void) {
  Result r;
  config("\"config_version\":0", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  CtlCommand c = config("\"config_version\":2147483647", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(2147483647, c.config.version);
}

void test_config_version_malformed_is_invalid_and_we_know_who_to_reply_to(void) {
  const char* bad[] = {
    "\"arms\":{}",                          // without config_version
    "\"config_version\":-1",
    "\"config_version\":2147483648",
    "\"config_version\":1.5",
    "\"config_version\":\"7\"",
    "\"config_version\":null",
    "\"config_version\":true",
  };
  for (const char* m : bad) {
    Result r;
    CtlCommand c = config(m, &r);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(Result::OK, r, m);
    TEST_ASSERT_EQUAL_MESSAGE(KindCtl::CONFIG, c.type, m);          // answered with ok:false invalid
    TEST_ASSERT_EQUAL_STRING_MESSAGE(RID, c.request_id, m);
  }
}

void test_max_value_at_the_compiled_ceiling_is_valid_and_above_it_is_not(void) {
  Result r;
  // pump 300, fan 3600, light 57600 (arms/limits.h)
  CtlCommand c = config("\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":300},"
                        "\"fan\":{\"max_value\":3600},\"light\":{\"max_value\":57600}}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL_UINT32(300, c.config.max_pump_s);
  TEST_ASSERT_EQUAL_UINT32(3600, c.config.max_fan_s);
  TEST_ASSERT_EQUAL_UINT32(57600, c.config.max_light_s);

  const char* above[] = {
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":301}}",
    "\"config_version\":1,\"arms\":{\"fan\":{\"max_value\":3601}}",
    "\"config_version\":1,\"arms\":{\"light\":{\"max_value\":57601}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":0}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":-5}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":40.5}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":\"40\"}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":null}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"max_value\":99999999999}}",
  };
  for (const char* m : above) {
    config(m, &r);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(Result::OK, r, m);
  }
}

void test_config_with_something_invalid_applies_nothing_not_even_partially(void) {
  // The pump was good and the fan was not: all or nothing.
  Result r;
  CtlCommand c = config("\"config_version\":3,\"arms\":{\"valve\":{\"max_value\":40},\"fan\":{\"max_value\":9999}},"
                        "\"sensors\":{\"soil_moisture\":{\"dry_adc\":2700,\"wet_adc\":800}}", &r);
  TEST_ASSERT_NOT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(KindCtl::CONFIG, c.type);
  const NodeConfig f = factoryConfig();
  TEST_ASSERT_EQUAL_UINT32(f.max_pump_s, c.config.max_pump_s);
  TEST_ASSERT_EQUAL(f.soil_dry, c.config.soil_dry);
  TEST_ASSERT_EQUAL(0, c.config.version);
}

void test_config_unknown_is_rejected_instead_of_guessed(void) {
  const char* bad[] = {
    "\"config_version\":1,\"arms\":{\"nave\":{\"max_value\":5}}",                 // arm outside the vocabulary
    "\"config_version\":1,\"arms\":{\"valve\":{\"ml_per_s\":4}}",                 // reserved, not yet accepted
    "\"config_version\":1,\"arms\":{\"valve\":{\"settle_ms\":1000}}",             // a lamp parameter, not a pump one
    "\"config_version\":1,\"arms\":{\"fan\":{\"ir_repeats\":2}}",
    "\"config_version\":1,\"arms\":{\"valve\":{\"cooldown_s\":60}}",              // only the server enforces it
    "\"config_version\":1,\"arms\":[1]",
    "\"config_version\":1,\"arms\":{\"valve\":5}",
    "\"config_version\":1,\"sensors\":{\"air_temp_hum\":{\"dry_adc\":1}}",
    "\"config_version\":1,\"sensors\":[1]",
    "\"config_version\":1,\"interval\":30",                                       // unknown top-level key
  };
  for (const char* m : bad) {
    Result r;
    config(m, &r);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(Result::OK, r, m);
  }
}

void test_config_for_an_arm_the_node_does_not_have_is_accepted_without_effect(void) {
  Result r;
  CtlCommand c = config("\"config_version\":2,\"arms\":{\"heater\":{\"max_value\":60},\"valve\":{\"max_value\":30}}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL_UINT32(30, c.config.max_pump_s);
}

void test_probe_calibration(void) {
  Result r;
  CtlCommand c = config("\"config_version\":1,\"sensors\":{\"soil_moisture\":{\"dry_adc\":4095,\"wet_adc\":0}}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL(4095, c.config.soil_dry);
  TEST_ASSERT_EQUAL(0, c.config.soil_wet);
  // The minimum separation of 200 (the same as the server's): 200 is fine, 199 is not.
  config("\"config_version\":1,\"sensors\":{\"soil_moisture\":{\"dry_adc\":1000,\"wet_adc\":800}}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  const char* bad[] = {
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":1000,\"wet_adc\":801}}",
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":800,\"wet_adc\":2000}}",   // inverted
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":4096,\"wet_adc\":0}}",
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":2700,\"wet_adc\":-1}}",
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":2700}}",                   // both or neither
    "\"sensors\":{\"soil_moisture\":{\"wet_adc\":800}}",
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":27.5,\"wet_adc\":800}}",
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":\"2700\",\"wet_adc\":800}}",
    "\"sensors\":{\"soil_moisture\":{\"dry_adc\":2700,\"wet_adc\":800,\"x\":1}}",
  };
  for (const char* m : bad) {
    char body[256];
    snprintf(body, sizeof(body), "\"config_version\":1,%s", m);
    config(body, &r);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(Result::OK, r, m);
  }
}

void test_lamp_params_with_their_limits(void) {
  Result r;
  CtlCommand c = config("\"config_version\":4,\"arms\":{\"light\":{\"settle_ms\":3500,\"step_pause_ms\":500,\"ir_repeats\":2}}", &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_EQUAL_UINT32(3500, c.config.light_wait_ms);
  TEST_ASSERT_EQUAL_UINT32(500, c.config.light_pause_ms);
  TEST_ASSERT_EQUAL_UINT32(2, c.config.light_repetitions);

  // The extremes are valid; one step outside is not.
  struct Case { const char* key; long min; long max; };
  const Case cases[] = { { "settle_ms", 500, 6000 }, { "step_pause_ms", 100, 2000 }, { "ir_repeats", 1, 3 } };
  for (const Case& k : cases) {
    char body[160];
    const long v[] = { k.min, k.max };
    for (long x : v) {
      snprintf(body, sizeof(body), "\"config_version\":1,\"arms\":{\"light\":{\"%s\":%ld}}", k.key, x);
      config(body, &r);
      TEST_ASSERT_EQUAL_MESSAGE(Result::OK, r, body);
    }
    const long outside[] = { k.min - 1, k.max + 1 };
    for (long x : outside) {
      snprintf(body, sizeof(body), "\"config_version\":1,\"arms\":{\"light\":{\"%s\":%ld}}", k.key, x);
      config(body, &r);
      TEST_ASSERT_NOT_EQUAL_MESSAGE(Result::OK, r, body);
    }
    snprintf(body, sizeof(body), "\"config_version\":1,\"arms\":{\"light\":{\"%s\":1.5}}", k.key);
    config(body, &r);
    TEST_ASSERT_NOT_EQUAL(Result::OK, r);
  }
}

void test_worst_possible_config_parses_and_fits_the_mqtt_buffer(void) {
  // Five arms with max_value, the three lamp parameters at their maximum, the probe and a 10-digit version:
  // the worst case the server measures (350 B of payload). With the topic, 439 B of packet: it fits in the 512 B.
  const char* json =
      "{\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\",\"kind\":\"config\",\"config_version\":2147483647,"
      "\"arms\":{\"valve\":{\"max_value\":300},\"light\":{\"max_value\":57600,\"settle_ms\":6000,\"step_pause_ms\":2000,\"ir_repeats\":3},"
      "\"fan\":{\"max_value\":3600},\"heater\":{\"max_value\":3600},\"doser\":{\"max_value\":3600}},"
      "\"sensors\":{\"soil_moisture\":{\"dry_adc\":4095,\"wet_adc\":0}}}";
  TEST_ASSERT_LESS_THAN(512 - 89, strlen(json));   // 89 B of MQTT header and topic with a 32-character device_id
  Result r;
  CtlCommand c = parse(json, &r);
  TEST_ASSERT_EQUAL(Result::OK, r);
  TEST_ASSERT_TRUE(configValid(c.config));
}

void test_configValid_rejects_whatever_arrives_corrupt_from_nvs(void) {
  NodeConfig c = factoryConfig();
  TEST_ASSERT_TRUE(configValid(c));
  NodeConfig m = c; m.magic = 0;                  TEST_ASSERT_FALSE(configValid(m));
  m = c; m.version = -3;                          TEST_ASSERT_FALSE(configValid(m));
  m = c; m.max_pump_s = 301;                     TEST_ASSERT_FALSE(configValid(m));
  m = c; m.max_fan_s = 3601;               TEST_ASSERT_FALSE(configValid(m));
  m = c; m.max_light_s = 57601;                     TEST_ASSERT_FALSE(configValid(m));
  m = c; m.max_pump_s = 300;                     TEST_ASSERT_TRUE(configValid(m));
  m = c; m.soil_dry = 2000; m.soil_wet = -1;   TEST_ASSERT_FALSE(configValid(m));   // half-set
  m = c; m.soil_dry = 2000; m.soil_wet = 1900; TEST_ASSERT_FALSE(configValid(m));
  m = c; m.soil_dry = 5000; m.soil_wet = 100;  TEST_ASSERT_FALSE(configValid(m));
  m = c; m.soil_dry = 2700; m.soil_wet = 800;  TEST_ASSERT_TRUE(configValid(m));
  m = c; m.light_wait_ms = 499;                   TEST_ASSERT_FALSE(configValid(m));
  m = c; m.light_wait_ms = 6001;                  TEST_ASSERT_FALSE(configValid(m));
  m = c; m.light_pause_ms = 99;                     TEST_ASSERT_FALSE(configValid(m));
  m = c; m.light_repetitions = 0;                  TEST_ASSERT_FALSE(configValid(m));
  m = c; m.light_repetitions = 4;                  TEST_ASSERT_FALSE(configValid(m));
}

void test_config_fits_as_is_in_an_unpadded_blob(void) {
  // It is stored with putBytes: ten 4 B fields, no padding that could differ between compilers.
  TEST_ASSERT_EQUAL(10 * 4, sizeof(NodeConfig));
}

// ---------------------------------------------------------------------------
// Lamp parameters (arms/remote_logic.h)
// ---------------------------------------------------------------------------
void test_factory_lamp_params_are_the_previous_constants(void) {
  const remote::LampParams f = remote::factoryLampParams();
  TEST_ASSERT_EQUAL_UINT32(2000, f.wait_ms);          // LAMP_WAIT_AFTER_IR_MS
  TEST_ASSERT_EQUAL_UINT32(remote::STEP_PAUSE_MS, f.pause_ms);
  TEST_ASSERT_EQUAL_UINT32(350, f.pause_ms);
  TEST_ASSERT_EQUAL_UINT32(1, f.repetitions);
  TEST_ASSERT_TRUE(remote::validLampParams(f));
}

void test_clamp_lamp_params_to_their_limits(void) {
  remote::LampParams p = remote::clampLampParams({ 0, 0, 0 });
  TEST_ASSERT_EQUAL_UINT32(500, p.wait_ms);
  TEST_ASSERT_EQUAL_UINT32(100, p.pause_ms);
  TEST_ASSERT_EQUAL_UINT32(1, p.repetitions);
  p = remote::clampLampParams({ 4000000000u, 4000000000u, 4000000000u });
  TEST_ASSERT_EQUAL_UINT32(6000, p.wait_ms);
  TEST_ASSERT_EQUAL_UINT32(2000, p.pause_ms);
  TEST_ASSERT_EQUAL_UINT32(3, p.repetitions);
  p = remote::clampLampParams({ 3000, 700, 2 });
  TEST_ASSERT_EQUAL_UINT32(3000, p.wait_ms);
  TEST_ASSERT_EQUAL_UINT32(700, p.pause_ms);
  TEST_ASSERT_EQUAL_UINT32(2, p.repetitions);
  TEST_ASSERT_TRUE(remote::validLampParams(p));
  TEST_ASSERT_FALSE(remote::validLampParams({ 3000, 700, 4 }));
}

void test_with_params_at_their_max_the_30_s_sweep_still_fits(void) {
  // 5-step dim: 4 pauses; `on` with verification: ~1 s of measurement + wait + ~1 s. Both under the server's 30 s.
  const uint32_t dim = 4u * remote::PAUSE_MAX_MS + 5u * (remote::REPETITIONS_MAX * 110u)   /* NEC: ~108 ms per repeat frame */;
  TEST_ASSERT_TRUE(dim < 30000u);
  const uint32_t on = 2000u + remote::WAIT_MAX_MS + 1000u;
  TEST_ASSERT_TRUE(on < 30000u);
  // The timer shutoff re-emits up to 3 times, waiting out the wait each time.
  TEST_ASSERT_TRUE(3u * (remote::WAIT_MAX_MS + 1000u) < 30000u);
}

// ---------------------------------------------------------------------------
// Classification of the measurements
// ---------------------------------------------------------------------------
void test_repeat_only_where_it_is_not_the_same_as_pressing_again(void) {
  const char* safe[] = { "NEC", "NEC_LIKE", "LG", "RC5", "RC6", "JVC" };
  const char* no_safe[] = { "SAMSUNG", "WHYNTER", "PANASONIC", "SHARP", "NIKAI", "SONY", "DISH" };
  // protocol x repetitions -> effective repetitions (the `repeat` argument of IRsend::send)
  for (const char* p : safe) {
    TEST_ASSERT_TRUE_MESSAGE(remote::safeRepetition(p), p);
    TEST_ASSERT_EQUAL_MESSAGE(0, remote::effectiveRepetitions(p, 1), p);
    TEST_ASSERT_EQUAL_MESSAGE(1, remote::effectiveRepetitions(p, 2), p);
    TEST_ASSERT_EQUAL_MESSAGE(2, remote::effectiveRepetitions(p, 3), p);
  }
  for (const char* p : no_safe) {
    TEST_ASSERT_FALSE_MESSAGE(remote::safeRepetition(p), p);
    for (uint32_t r = 1; r <= 3; r++) TEST_ASSERT_EQUAL_MESSAGE(0, remote::effectiveRepetitions(p, r), p);
  }
}

void test_effective_repetitions_defensive(void) {
  TEST_ASSERT_EQUAL(0, remote::effectiveRepetitions(nullptr, 3));
  TEST_ASSERT_EQUAL(0, remote::effectiveRepetitions("", 3));
  TEST_ASSERT_EQUAL(0, remote::effectiveRepetitions("nec", 3));           // exact vocabulary
  TEST_ASSERT_EQUAL(0, remote::effectiveRepetitions("NEC", 0));           // out of range gets clamped
  TEST_ASSERT_EQUAL(2, remote::effectiveRepetitions("NEC", 4000000000u));
  // Every protocol in the closed list is classified, and the list of safe ones is a subset of it.
  const char* list[] = { "NEC","NEC_LIKE","SAMSUNG","LG","WHYNTER","SONY","RC5","RC6","JVC","PANASONIC","SHARP","NIKAI","DISH" };
  int safe = 0;
  for (const char* p : list) { TEST_ASSERT_TRUE(irProtocolSupported(p, nullptr)); if (remote::safeRepetition(p)) safe++; }
  TEST_ASSERT_EQUAL(6, safe);
}

void test_classify_the_soil_probe(void) {
  SensorVerdict v = classifySoil(4095);
  TEST_ASSERT_EQUAL(SensorState::DISCONNECTED, v.state);
  TEST_ASSERT_EQUAL(DiagReason::DISCONNECTED, v.reason);
  TEST_ASSERT_EQUAL(SensorState::DISCONNECTED, classifySoil(4090).state);
  TEST_ASSERT_EQUAL(SensorState::OK, classifySoil(4089).state);
  v = classifySoil(0);
  TEST_ASSERT_EQUAL(DiagReason::SHORT, v.reason);                       // the diagnostic refines it: short circuit
  TEST_ASSERT_EQUAL(SensorState::OUT_OF_RANGE, v.state);              // in a reading it is an impossible value
  TEST_ASSERT_EQUAL(DiagReason::SHORT, classifySoil(5).reason);
  TEST_ASSERT_EQUAL(SensorState::OK, classifySoil(6).state);
  v = classifySoil(2598);   // the probe in air, factory state
  TEST_ASSERT_EQUAL(SensorState::OK, v.state);
  TEST_ASSERT_EQUAL(DiagReason::NONE, v.reason);
  TEST_ASSERT_EQUAL(SensorState::OK, classifySoil(759).state);     // and in water
}

void test_classify_the_dht11(void) {
  TEST_ASSERT_EQUAL(SensorState::OK, classifyAir(true, true).state);
  TEST_ASSERT_EQUAL(DiagReason::NONE, classifyAir(true, true).reason);
  TEST_ASSERT_EQUAL(SensorState::NO_RESPONSE, classifyAir(false, false).state);
  TEST_ASSERT_EQUAL(DiagReason::NO_RESPONSE, classifyAir(false, false).reason);
  TEST_ASSERT_EQUAL(SensorState::OUT_OF_RANGE, classifyAir(true, false).state);
  TEST_ASSERT_EQUAL(DiagReason::OUT_OF_RANGE, classifyAir(true, false).reason);
}

void test_state_and_reason_texts_are_the_contract_ones(void) {
  TEST_ASSERT_EQUAL_STRING("ok", stateName(SensorState::OK));
  TEST_ASSERT_EQUAL_STRING("no_response", stateName(SensorState::NO_RESPONSE));
  TEST_ASSERT_EQUAL_STRING("disconnected", stateName(SensorState::DISCONNECTED));
  TEST_ASSERT_EQUAL_STRING("out_of_range", stateName(SensorState::OUT_OF_RANGE));
  const char* reasons[] = { "", "no_response", "disconnected", "short", "out_of_range", "no_effect", "error", "unverified" };
  for (uint8_t i = 0; i <= (uint8_t)DiagReason::UNVERIFIED; i++)
    TEST_ASSERT_EQUAL_STRING(reasons[i], reasonName((DiagReason)i));
  TEST_ASSERT_EQUAL(DiagReason::NONE, stateReason(SensorState::OK));
  TEST_ASSERT_EQUAL(DiagReason::DISCONNECTED, stateReason(SensorState::DISCONNECTED));
}

// ---------------------------------------------------------------------------
// The diagnostic result
// ---------------------------------------------------------------------------
static DiagElement el(const char* t, bool ok, DiagReason m) {
  DiagElement e{};
  e.type = t; e.ok = ok; e.reason = m;
  return e;
}

void test_selftest_result_with_the_8_11_2_shape(void) {
  DiagElement s[2] = { el("air_temp_hum", true, DiagReason::NONE), el("soil_moisture", false, DiagReason::DISCONNECTED) };
  s[0].sample = { { "temp", "hum", nullptr }, { 23.5f, 55.0f, 0 }, 2 };
  s[1].sample = { { "raw", nullptr, nullptr }, { 4095.0f, 0, 0 }, 1 };
  DiagElement a[1] = { el("valve", true, DiagReason::UNVERIFIED) };
  const size_t n = buildSelftestResult(buf, sizeof(buf), "esp32-a1b2c3d4", RID, s, 2, a, 1);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"device_id\":\"esp32-a1b2c3d4\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"request_id\":\"c4a1e2d3-5b6f-4a7b-8c9d-0e1f2a3b4c5d\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"selftest\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ok\":true,\"sensors\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "{\"type\":\"air_temp_hum\",\"ok\":true,\"reason\":null,\"sample\":{\"temp\":23.5,\"hum\":55"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "{\"type\":\"soil_moisture\",\"ok\":false,\"reason\":\"disconnected\",\"sample\":{\"raw\":4095"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "{\"type\":\"valve\",\"ok\":true,\"reason\":\"unverified\"}"));
  TEST_ASSERT_EQUAL(n, strlen(buf));
}

void test_selftest_never_sends_what_the_server_rejects_with_422(void) {
  DiagElement a;
  // ok:true with a failure reason
  a = el("valve", true, DiagReason::NO_RESPONSE);  TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  a = el("valve", true, DiagReason::DISCONNECTED); TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  a = el("valve", true, DiagReason::ERROR);        TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  // ok:false without a reason or with unverified
  a = el("valve", false, DiagReason::NONE);     TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  a = el("valve", false, DiagReason::UNVERIFIED);  TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  // no type, no elements, too many
  a = el(nullptr, true, DiagReason::NONE);      TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  TEST_ASSERT_EQUAL(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, nullptr, 0));
  // the valid ones do go through
  a = el("valve", true, DiagReason::NONE);      TEST_ASSERT_GREATER_THAN(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  a = el("valve", true, DiagReason::UNVERIFIED);   TEST_ASSERT_GREATER_THAN(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  a = el("valve", false, DiagReason::ERROR);       TEST_ASSERT_GREATER_THAN(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
  a = el("valve", false, DiagReason::NO_EFFECT);   TEST_ASSERT_GREATER_THAN(0, buildSelftestResult(buf, sizeof(buf), "d", RID, nullptr, 0, &a, 1));
}

void test_all_failure_reasons_come_from_the_closed_list_with_ok_false(void) {
  const char* list[] = { "no_response", "disconnected", "short", "out_of_range", "no_effect", "error" };
  for (uint8_t m = (uint8_t)DiagReason::NO_RESPONSE; m <= (uint8_t)DiagReason::ERROR; m++) {
    DiagElement a = el("soil_moisture", false, (DiagReason)m);
    TEST_ASSERT_GREATER_THAN(0, buildSelftestResult(buf, sizeof(buf), "d", RID, &a, 1, nullptr, 0));
    char expected[64];
    snprintf(expected, sizeof(expected), "\"reason\":\"%s\"", list[m - 1]);
    TEST_ASSERT_NOT_NULL(strstr(buf, expected));
  }
}

void test_sample_with_nan_does_not_send_that_key(void) {
  DiagElement a = el("air_temp_hum", false, DiagReason::NO_RESPONSE);
  a.sample = { { "temp", "hum", nullptr }, { NAN, NAN, 0 }, 2 };
  TEST_ASSERT_GREATER_THAN(0, buildSelftestResult(buf, sizeof(buf), "d", RID, &a, 1, nullptr, 0));
  TEST_ASSERT_NULL(strstr(buf, "nan"));
  TEST_ASSERT_NULL(strstr(buf, "NaN"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"sample\":{}"));
}

void test_full_selftest_fits_the_buffer_and_the_servers_4_kb(void) {
  DiagElement s[5], a[3];
  const char* types[] = { "air_temp_hum", "soil_moisture", "light", "camera", "ir_receiver" };
  for (int i = 0; i < 5; i++) {
    s[i] = el(types[i], i != 1, i == 1 ? DiagReason::DISCONNECTED : DiagReason::NONE);
    s[i].sample = { { "temp", "hum", "value" }, { 23.5f, 55.0f, 43.2f }, 3 };
  }
  const char* arms[] = { "light", "fan", "valve" };
  for (int i = 0; i < 3; i++) a[i] = el(arms[i], true, DiagReason::UNVERIFIED);
  char large[1024];   // JSON_OUTPUT_BUFFER
  const size_t n = buildSelftestResult(large, sizeof(large), "esp32-a1b2c3d4", RID, s, 5, a, 3);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_LESS_THAN(4096, n);
  printf("full selftest: %u B\n", (unsigned)n);
}

void test_config_and_reboot_and_error_results(void) {
  size_t n = buildConfigResult(buf, sizeof(buf), "esp32-x", RID, 7);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"config\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ok\":true"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"config_version\":7"));
  TEST_ASSERT_EQUAL(0, buildConfigResult(buf, sizeof(buf), "esp32-x", RID, -1));

  n = buildCtlResult(buf, sizeof(buf), "esp32-x", RID, KindCtl::REBOOT, nullptr);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"reboot\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ok\":true"));
  TEST_ASSERT_NULL(strstr(buf, "error"));

  n = buildCtlResult(buf, sizeof(buf), "esp32-x", RID, KindCtl::CONFIG, "invalid");
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"config\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"ok\":false"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"error\":\"invalid\""));

  n = buildCtlResult(buf, sizeof(buf), "esp32-x", RID, KindCtl::SENSOR_READ, "unsupported");
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"kind\":\"sensor_read\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"error\":\"unsupported\""));

  for (const char* e : { "busy", "unsupported", "invalid", "error" })
    TEST_ASSERT_GREATER_THAN(0, buildCtlResult(buf, sizeof(buf), "esp32-x", RID, KindCtl::SELFTEST, e));
  TEST_ASSERT_EQUAL(0, buildCtlResult(buf, sizeof(buf), "esp32-x", RID, KindCtl::SELFTEST, "timeout"));
  TEST_ASSERT_EQUAL(0, buildCtlResult(buf, sizeof(buf), "esp32-x", RID, KindCtl::NONE, nullptr));
  TEST_ASSERT_EQUAL(0, buildCtlResult(buf, sizeof(buf), "esp32-x", nullptr, KindCtl::REBOOT, nullptr));
}

void test_results_do_not_fit_a_tiny_buffer_and_return_zero(void) {
  char small[40];
  TEST_ASSERT_EQUAL(0, buildCtlResult(small, sizeof(small), "esp32-x", RID, KindCtl::REBOOT, nullptr));
  TEST_ASSERT_EQUAL(0, buildConfigResult(small, sizeof(small), "esp32-x", RID, 1));
}

// ---------------------------------------------------------------------------
// topic, features, config_version and sensor_status in /readings
// ---------------------------------------------------------------------------
void test_topicCtlCmd(void) {
  char t[64];
  TEST_ASSERT_EQUAL(strlen("jardinero/esp32-a1b2c3d4/ctl_cmd"), topicCtlCmd(t, sizeof(t), "esp32-a1b2c3d4"));
  TEST_ASSERT_EQUAL_STRING("jardinero/esp32-a1b2c3d4/ctl_cmd", t);
  TEST_ASSERT_EQUAL(0, topicCtlCmd(t, sizeof(t), ""));
  TEST_ASSERT_EQUAL(0, topicCtlCmd(t, 10, "esp32-a1b2c3d4"));
}

void test_capabilities_declares_the_five_node_features(void) {
  // Only what the firmware implements, in EVERY /capabilities.
  TEST_ASSERT_EQUAL(5, N_NODE_FEATURES);
  TEST_ASSERT_EQUAL_STRING("ctl", NODE_FEATURES[0]);
  TEST_ASSERT_EQUAL_STRING("heartbeat", NODE_FEATURES[1]);
  TEST_ASSERT_EQUAL_STRING("interval_2880", NODE_FEATURES[2]);
  TEST_ASSERT_EQUAL_STRING("next_read_at", NODE_FEATURES[3]);
  TEST_ASSERT_EQUAL_STRING("next_photo_at", NODE_FEATURES[4]);
  const SensorInfo sensors[] = { { "air_temp_hum", "DHT11", true, nullptr } };
  const ArmInfo arms[] = { { "valve", "GPIO41", true } };
  const size_t n = buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0", sensors, 1, arms, 1,
                                         NODE_FEATURES, N_NODE_FEATURES);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"features\":[\"ctl\",\"heartbeat\",\"interval_2880\",\"next_read_at\",\"next_photo_at\"]"));
  // and a shorter list still gets built
  const char* oldest[] = { "ctl", "heartbeat", "interval_2880", "next_read_at", "next_photo_at" };
  TEST_ASSERT_GREATER_THAN(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0", sensors, 1, arms, 1, oldest, 5));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"features\":[\"ctl\",\"heartbeat\",\"interval_2880\",\"next_read_at\",\"next_photo_at\"]"));
}

void test_capabilities_without_features_is_the_usual_body(void) {
  const SensorInfo sensors[] = { { "air_temp_hum", "DHT11", true, nullptr } };
  const ArmInfo arms[] = { { "valve", "GPIO41", true } };
  TEST_ASSERT_GREATER_THAN(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0", sensors, 1, arms, 1));
  TEST_ASSERT_NULL(strstr(buf, "features"));
}

void test_capabilities_does_not_send_a_feature_the_server_would_reject(void) {
  const SensorInfo sensors[] = { { "air_temp_hum", "DHT11", true, nullptr } };
  const ArmInfo arms[] = { { "valve", "GPIO41", true } };
  const char* bad[] = { "Ctl", "ctl-2", "ctl x", "", "ñ", "abcdefghijklmnopqrstuvwxyz0123456789" };
  for (const char* m : bad) {
    const char* f[] = { m };
    TEST_ASSERT_EQUAL_MESSAGE(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0", sensors, 1, arms, 1, f, 1), m);
  }
  const char* tooMany[17];
  for (auto& x : tooMany) x = "ctl";
  TEST_ASSERT_EQUAL(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0", sensors, 1, arms, 1, tooMany, 17));
  TEST_ASSERT_EQUAL(0, buildCapabilities(buf, sizeof(buf), "esp32-x", "0.1.0", sensors, 1, arms, 1, nullptr, 2));
}

static Reading testReading() {
  Reading l;
  initialize(l);
  l.air_temp = 24.0f; l.air_humidity = 50.0f; l.soil_moisture = 41.0f;
  l.light_unit = "luma";
  setReadingId(l, "9f2c1d84-3b7a-4e51-9c0d-2f6a8b1e4d33");
  return l;
}

void test_readings_carries_config_version_and_sensor_status(void) {
  const Reading l = testReading();
  const SensorStateEntry sensorStates[] = {
    { "air_temp_hum", SensorState::OK }, { "soil_moisture", SensorState::DISCONNECTED },
    { "camera", SensorState::OK }, { "ir_receiver", SensorState::NO_RESPONSE },
    { "light", SensorState::OUT_OF_RANGE },
  };
  const ExtrasReading ex = { 7, sensorStates, 5 };
  const size_t n = buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false, nullptr, &ex);
  TEST_ASSERT_GREATER_THAN(0, n);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"config_version\":7"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"sensor_status\":{\"air_temp_hum\":\"ok\",\"soil_moisture\":\"disconnected\","
                                    "\"camera\":\"ok\",\"ir_receiver\":\"no_response\",\"light\":\"out_of_range\"}"));
  // they are siblings of `reading`, not inside it
  const char* inside = strstr(buf, "\"reading\":{");
  const char* end = strchr(inside, '}');
  TEST_ASSERT_TRUE(strstr(buf, "\"config_version\"") > end);
  TEST_ASSERT_TRUE(strstr(buf, "\"sensor_status\"") > end);
}

void test_readings_config_version_zero_is_sent_and_minus_one_is_not(void) {
  const Reading l = testReading();
  ExtrasReading ex = { 0, nullptr, 0 };
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false, nullptr, &ex));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"config_version\":0"));   // "never configured" is also reported
  TEST_ASSERT_NULL(strstr(buf, "sensor_status"));
  ex = { -1, nullptr, 0 };
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false, nullptr, &ex));
  TEST_ASSERT_NULL(strstr(buf, "config_version"));
}

void test_readings_without_extras_is_byte_for_byte_the_old_one(void) {
  const Reading l = testReading();
  char a[2048], b[2048];
  const size_t na = buildReadings(a, sizeof(a), "esp32-x", l, nullptr, false);
  const size_t nb = buildReadings(b, sizeof(b), "esp32-x", l, nullptr, false, nullptr, nullptr);
  TEST_ASSERT_EQUAL(na, nb);
  TEST_ASSERT_EQUAL_STRING(a, b);
  TEST_ASSERT_NULL(strstr(a, "config_version"));
}

void test_readings_with_request_id_and_extras_together(void) {
  const Reading l = testReading();
  const SensorStateEntry sensorStates[] = { { "air_temp_hum", SensorState::OK } };
  const ExtrasReading ex = { 3, sensorStates, 1 };
  TEST_ASSERT_GREATER_THAN(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false, RID, &ex));
  TEST_ASSERT_NOT_NULL(strstr(buf, RID));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"config_version\":3"));
}

void test_worst_case_reading_without_photo_fits_the_1_kb_buffer(void) {
  Reading l = testReading();
  l.soil_temp = 21.123f; l.light_value = 62.5f; l.light_natural = 47.25f; l.light_artificial = 15.25f;
  l.light_raw_natural = 123.456f; l.light_raw_artificial = 12.345f;
  l.npk_n = 1.5f; l.npk_p = 2.5f; l.npk_k = 3.5f; l.ts_device = 1794571200u;
  const SensorStateEntry sensorStates[] = {
    { "air_temp_hum", SensorState::NO_RESPONSE }, { "soil_moisture", SensorState::DISCONNECTED },
    { "camera", SensorState::NO_RESPONSE }, { "ir_receiver", SensorState::NO_RESPONSE },
    { "light", SensorState::OUT_OF_RANGE },
  };
  const ExtrasReading ex = { 2147483647, sensorStates, 5 };
  char kb[1024];
  const size_t n = buildReadings(kb, sizeof(kb), "esp32-a1b2c3d4", l, nullptr, true, RID, &ex);
  TEST_ASSERT_GREATER_THAN(0, n);
  printf("worst-case reading without photo: %u B of 1024\n", (unsigned)n);
}

void test_readings_rejects_a_state_without_type(void) {
  const Reading l = testReading();
  const SensorStateEntry sensorStates[] = { { nullptr, SensorState::OK } };
  const ExtrasReading ex = { 1, sensorStates, 1 };
  TEST_ASSERT_EQUAL(0, buildReadings(buf, sizeof(buf), "esp32-x", l, nullptr, false, nullptr, &ex));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_selftest_reboot_and_sensor_read_parse);
  RUN_TEST(test_each_kind_name_is_the_contract_one);
  RUN_TEST(test_request_id_missing_or_not_uuid_v4_gets_no_reply);
  RUN_TEST(test_kind_outside_the_closed_list_is_not_handled);
  RUN_TEST(test_json_broken_empty_or_huge_is_rejected);
  RUN_TEST(test_config_from_the_contract_is_applied_field_by_field);
  RUN_TEST(test_config_without_arms_or_sensors_is_all_factory_with_its_version);
  RUN_TEST(test_ctl_order_over_512_bytes_parses);
  RUN_TEST(test_config_version_zero_and_the_max_are_valid);
  RUN_TEST(test_config_version_malformed_is_invalid_and_we_know_who_to_reply_to);
  RUN_TEST(test_max_value_at_the_compiled_ceiling_is_valid_and_above_it_is_not);
  RUN_TEST(test_config_with_something_invalid_applies_nothing_not_even_partially);
  RUN_TEST(test_config_unknown_is_rejected_instead_of_guessed);
  RUN_TEST(test_config_for_an_arm_the_node_does_not_have_is_accepted_without_effect);
  RUN_TEST(test_probe_calibration);
  RUN_TEST(test_lamp_params_with_their_limits);
  RUN_TEST(test_worst_possible_config_parses_and_fits_the_mqtt_buffer);
  RUN_TEST(test_configValid_rejects_whatever_arrives_corrupt_from_nvs);
  RUN_TEST(test_config_fits_as_is_in_an_unpadded_blob);
  RUN_TEST(test_factory_lamp_params_are_the_previous_constants);
  RUN_TEST(test_clamp_lamp_params_to_their_limits);
  RUN_TEST(test_with_params_at_their_max_the_30_s_sweep_still_fits);
  RUN_TEST(test_repeat_only_where_it_is_not_the_same_as_pressing_again);
  RUN_TEST(test_effective_repetitions_defensive);
  RUN_TEST(test_classify_the_soil_probe);
  RUN_TEST(test_classify_the_dht11);
  RUN_TEST(test_state_and_reason_texts_are_the_contract_ones);
  RUN_TEST(test_selftest_result_with_the_8_11_2_shape);
  RUN_TEST(test_selftest_never_sends_what_the_server_rejects_with_422);
  RUN_TEST(test_all_failure_reasons_come_from_the_closed_list_with_ok_false);
  RUN_TEST(test_sample_with_nan_does_not_send_that_key);
  RUN_TEST(test_full_selftest_fits_the_buffer_and_the_servers_4_kb);
  RUN_TEST(test_config_and_reboot_and_error_results);
  RUN_TEST(test_results_do_not_fit_a_tiny_buffer_and_return_zero);
  RUN_TEST(test_topicCtlCmd);
  RUN_TEST(test_capabilities_declares_the_five_node_features);
  RUN_TEST(test_capabilities_without_features_is_the_usual_body);
  RUN_TEST(test_capabilities_does_not_send_a_feature_the_server_would_reject);
  RUN_TEST(test_readings_carries_config_version_and_sensor_status);
  RUN_TEST(test_readings_config_version_zero_is_sent_and_minus_one_is_not);
  RUN_TEST(test_readings_without_extras_is_byte_for_byte_the_old_one);
  RUN_TEST(test_readings_with_request_id_and_extras_together);
  RUN_TEST(test_worst_case_reading_without_photo_fits_the_1_kb_buffer);
  RUN_TEST(test_readings_rejects_a_state_without_type);
  return UNITY_END();
}
