#include "encoder.h"

#include <Arduino.h>

#include "config.h"

EncoderBank *EncoderBank::instance_ = nullptr;

namespace {
using namespace vishwa_config;

bool pinUsable(int8_t pin) { return pin >= 0; }

void attachChannel(uint8_t channel, int8_t pin, void (*isr)()) {
  if (!pinUsable(pin)) return;
  if (ENCODER_USE_PULLUP) {
    pinMode(pin, INPUT_PULLUP);
  } else {
    pinMode(pin, INPUT);
  }
  attachInterrupt(digitalPinToInterrupt(static_cast<uint8_t>(pin)), isr, CHANGE);
  (void)channel;
}
}  // namespace

void EncoderBank::begin() {
  instance_ = this;
  configured_mask_ = 0;
  valid_mask_ = 0;
  for (uint8_t i = 0; i < 6; ++i) {
    counts_[i] = 0;
    last_counts_[i] = 0;
    counts_per_rev_[i] = ENCODER_COUNTS_PER_WHEEL_REV[i];
    invert_[i] = ENCODER_INVERT_DIRECTION[i];
    if (ENCODER_COUNTS_PER_WHEEL_REV[i] > 0 && pinUsable(PIN_ENCODER_A[i]) &&
        pinUsable(PIN_ENCODER_B[i]) && PIN_ENCODER_A[i] != PIN_ENCODER_B[i]) {
      configured_mask_ |= static_cast<uint8_t>(1u << i);
    }
  }
  void (*isrs[6])() = {isr0, isr1, isr2, isr3, isr4, isr5};
  for (uint8_t i = 0; i < 6; ++i) {
    if (configured_mask_ & (1u << i)) {
      attachChannel(i, PIN_ENCODER_A[i], isrs[i]);
      attachChannel(i, PIN_ENCODER_B[i], isrs[i]);
    }
  }
  last_update_ms_ = millis();
}

void EncoderBank::handle(uint8_t channel) {
  if (instance_ == nullptr || channel >= 6) return;
  const bool a = digitalReadFast(static_cast<uint8_t>(PIN_ENCODER_A[channel]));
  const bool b = digitalReadFast(static_cast<uint8_t>(PIN_ENCODER_B[channel]));
  // Standard x4 quadrature decoding: both A and B trigger on CHANGE; an equal
  // state increments, an unequal state decrements. Direction inversion is
  // applied later in loop context.
  if (a == b) {
    instance_->counts_[channel] = instance_->counts_[channel] + 1;
  } else {
    instance_->counts_[channel] = instance_->counts_[channel] - 1;
  }
}

void EncoderBank::isr0() { handle(0); }
void EncoderBank::isr1() { handle(1); }
void EncoderBank::isr2() { handle(2); }
void EncoderBank::isr3() { handle(3); }
void EncoderBank::isr4() { handle(4); }
void EncoderBank::isr5() { handle(5); }

void EncoderBank::snapshot(int32_t out[6]) {
  noInterrupts();
  for (uint8_t i = 0; i < 6; ++i) {
    out[i] = counts_[i];
  }
  interrupts();
}

uint8_t EncoderBank::updateSpeeds(uint32_t now_ms, int16_t measured_rpm[6], int32_t raw_counts[6]) {
  int32_t current[6];
  snapshot(current);
  const uint32_t dt_ms = now_ms - last_update_ms_;
  last_update_ms_ = now_ms;
  valid_mask_ = configured_mask_;
  for (uint8_t i = 0; i < 6; ++i) {
    raw_counts[i] = current[i];
    if (!(configured_mask_ & (1u << i))) {
      measured_rpm[i] = 0;  // Not valid; encoder_valid_mask bit is 0.
      last_counts_[i] = current[i];
      continue;
    }
    // Unsigned subtraction handles 32-bit counter wrap correctly.
    const int32_t delta = static_cast<int32_t>(static_cast<uint32_t>(current[i]) - static_cast<uint32_t>(last_counts_[i]));
    last_counts_[i] = current[i];
    if (dt_ms == 0) {
      measured_rpm[i] = 0;
      continue;
    }
    float rpm = (static_cast<float>(delta) * 60000.0f) / (static_cast<float>(counts_per_rev_[i]) * static_cast<float>(dt_ms));
    if (invert_[i]) rpm = -rpm;
    if (rpm > 32767.0f) rpm = 32767.0f;
    if (rpm < -32768.0f) rpm = -32768.0f;
    measured_rpm[i] = static_cast<int16_t>(rpm >= 0.0f ? rpm + 0.5f : rpm - 0.5f);
  }
  return valid_mask_;
}
