// ===========================================================================
// pulse_arm.cpp — See pulse_arm.h.
// ===========================================================================
#include "arms/pulse_arm.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>

namespace arms {
namespace pulse {

namespace {
// After the deadline, how long to wait for the timer before loop() switches off on its own.
constexpr uint32_t SAFETY_NET_MARGIN_MS = 1000;

// The clock for the measurements: esp_timer's (microseconds since boot, the
// same one the timer fires from), in 32-bit ms. The same clock for the start
// and the end: `duration_ms` is the difference, and it wraps correctly.
uint32_t nowMs() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }
}  // namespace

PulseArm::PulseArm(const char* type, const char* channel, int pin, uint32_t compiledCeiling_s)
    : type_(type), channel_(channel), pin_(pin), compiled_s_(compiledCeiling_s) {}

void PulseArm::lower() const {
  if (pin_ >= 0) gpio_set_level((gpio_num_t)pin_, 0);
}

void PulseArm::forceLow() const {
  if (pin_ < 0) return;
  digitalWrite(pin_, LOW);   // latch LOW before enabling the output
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
}

// esp_timer callback (esp_timer task, NOT loop()): switches off and signals.
// The time is taken AFTER switching off, and published before the flag.
void PulseArm::onElapsed(void* self) {
  PulseArm* a = static_cast<PulseArm*>(self);
  a->lower();
  a->endMs_.store(nowMs(), std::memory_order_relaxed);
  a->end_.store(true, std::memory_order_release);
}

void PulseArm::begin() {
  if (pin_ < 0) return;
  forceLow();
  const esp_timer_create_args_t args = { &PulseArm::onElapsed, this, ESP_TIMER_TASK, type_, true };
  esp_timer_handle_t h = nullptr;
  if (esp_timer_create(&args, &h) == ESP_OK) {
    timer_ = h;
  } else {
    // Without a timer there is no arm: request() rejects it. Better no arm than no shutoff.
    Serial.printf("[%s] could not create the hardware timer: arm disabled.\n", type_);
  }
}

Decision PulseArm::request(float value_s, const char* decision_id) {
  if (pin_ < 0 || !timer_) return Decision::INVALID;
  const uint32_t start = nowMs();
  const Decision d = logic_.request(value_s, effectiveCeiling(), decision_id, start);
  if (d != Decision::ACCEPTED) return d;

  end_.store(false, std::memory_order_relaxed);
  digitalWrite(pin_, HIGH);
  const esp_err_t e = esp_timer_start_once((esp_timer_handle_t)timer_,
                                           (uint64_t)logic_.deadlineMs() * 1000ULL);
  if (e != ESP_OK) {
    // The shutoff could not be armed: the motor is not left on.
    lower();
    logic_.done(nowMs());
    logic_.ackPublished();
    Serial.printf("[%s] esp_timer_start_once failed (%d): command discarded.\n", type_, (int)e);
    return Decision::INVALID;
  }
  return Decision::ACCEPTED;
}

bool PulseArm::stop() {
  if (!logic_.running()) return false;
  esp_timer_stop((esp_timer_handle_t)timer_);
  lower();
  logic_.done(nowMs());
  return true;
}

void PulseArm::update() {
  if (!logic_.running()) return;
  if (end_.load(std::memory_order_acquire)) {
    logic_.done(endMs_.load(std::memory_order_relaxed));
    return;
  }
  // Safety net: the timer should have fired by now.
  if (logic_.expired(nowMs(), SAFETY_NET_MARGIN_MS)) {
    esp_timer_stop((esp_timer_handle_t)timer_);
    lower();
    logic_.done(nowMs());
    Serial.printf("[%s] the hardware timer did not fire: switched off from loop().\n", type_);
  }
}

}  // namespace pulse
}  // namespace arms
