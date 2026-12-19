#include "servo_control.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"

using namespace vishwa;
using namespace vishwa_config;

namespace {

bool withinLimits(uint8_t index, float angle) {
  return isfinite(angle) && angle >= SERVO_MIN_DEG[index] && angle <= SERVO_MAX_DEG[index] &&
         SERVO_MIN_DEG[index] >= 0.0f && SERVO_MAX_DEG[index] <= 180.0f &&
         SERVO_MIN_DEG[index] < SERVO_MAX_DEG[index] && SERVO_PULSE_MIN_US < SERVO_PULSE_MAX_US;
}

}  // namespace

bool ServoControl::attachPin(uint8_t index) {
  if (index >= SERVO_COUNT || !configured_[index] || attached_[index]) return attached_[index];
  const int pin = SERVO_PINS[index];
  if (pin < 0) return false;
  if (!ledcAttach(static_cast<uint8_t>(pin), SERVO_PWM_FREQUENCY_HZ, SERVO_PWM_RESOLUTION_BITS)) {
    state_[index] = SERVO_STATE_UNCONFIGURED;
    return false;
  }
  attached_[index] = true;
  attached_mask_ |= static_cast<uint8_t>(1u << index);
  return true;
}

void ServoControl::writePosition(uint8_t index) {
  if (index >= SERVO_COUNT || !attached_[index]) return;
  float fraction = position_deg_[index] / 180.0f;
  if (fraction < 0.0f) fraction = 0.0f;
  if (fraction > 1.0f) fraction = 1.0f;
  const float pulse_us = static_cast<float>(SERVO_PULSE_MIN_US) +
                         fraction * static_cast<float>(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US);
  const uint32_t full_scale = (1UL << SERVO_PWM_RESOLUTION_BITS) - 1UL;
  // duty counts = pulse_us * frequency_hz * 2^bits / 1,000,000
  uint32_t duty = static_cast<uint32_t>(pulse_us * static_cast<float>(SERVO_PWM_FREQUENCY_HZ) *
                                            static_cast<float>(full_scale + 1UL) / 1000000.0f + 0.5f);
  if (duty > full_scale) duty = full_scale;
  ledcWrite(static_cast<uint8_t>(SERVO_PINS[index]), duty);
}

void ServoControl::begin(uint32_t now_ms) {
  configured_mask_ = 0;
  attached_mask_ = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    configured_[i] = false;
    attached_[i] = false;
    position_deg_[i] = 0.0f;
    target_deg_[i] = 0.0f;
    state_[i] = SERVO_STATE_UNCONFIGURED;
    if (SERVO_PINS[i] < 0) continue;
    // Reject an internally inconsistent limit/pulse configuration instead of
    // driving a servo to an unknown pulse width.
    if (!withinLimits(i, SERVO_SAFE_DEG[i])) continue;
    bool presets_ok = true;
    for (uint8_t p = 0; p < SERVO_PRESET_COUNT; ++p) {
      if (!withinLimits(i, SERVO_PRESETS_DEG[i][p])) presets_ok = false;
    }
    if (!presets_ok) continue;

    configured_[i] = true;
    configured_mask_ |= static_cast<uint8_t>(1u << i);
    position_deg_[i] = SERVO_SAFE_DEG[i];
    target_deg_[i] = SERVO_SAFE_DEG[i];
    if (attachPin(i)) {
      writePosition(i);  // Boot/safe position immediately.
      state_[i] = SERVO_STATE_AT_TARGET;
    } else {
      configured_[i] = false;
      configured_mask_ &= static_cast<uint8_t>(~(1u << i));
      state_[i] = SERVO_STATE_UNCONFIGURED;
    }
  }
  last_update_ms_ = now_ms;
}

bool ServoControl::setAngle(uint8_t index, float angle_deg) {
  if (index >= SERVO_COUNT || !configured_[index]) return false;
  if (!withinLimits(index, angle_deg)) return false;
  if (!attached_[index] && !attachPin(index)) return false;
  return setTarget(index, angle_deg);
}

bool ServoControl::applyPreset(uint8_t index, uint8_t preset_index) {
  if (index >= SERVO_COUNT || preset_index >= SERVO_PRESET_COUNT) return false;
  return setAngle(index, SERVO_PRESETS_DEG[index][preset_index]);
}

bool ServoControl::setTarget(uint8_t index, float angle_deg) {
  if (index >= SERVO_COUNT || !configured_[index] || !attached_[index]) return false;
  target_deg_[index] = angle_deg;
  state_[index] = fabsf(target_deg_[index] - position_deg_[index]) <= 0.05f ? SERVO_STATE_AT_TARGET
                                                                           : SERVO_STATE_MOVING;
  return true;
}

bool ServoControl::hold(uint8_t index) {
  if (index >= SERVO_COUNT || !configured_[index]) return false;
  // Holding requires pulses; a detached servo has no holding torque.
  if (!attached_[index]) return false;
  target_deg_[index] = position_deg_[index];
  state_[index] = SERVO_STATE_AT_TARGET;
  return true;
}

bool ServoControl::detach(uint8_t index) {
  if (index >= SERVO_COUNT || !configured_[index]) return false;
  if (attached_[index]) {
    ledcDetach(static_cast<uint8_t>(SERVO_PINS[index]));
    attached_[index] = false;
    attached_mask_ &= static_cast<uint8_t>(~(1u << index));
  }
  target_deg_[index] = position_deg_[index];
  state_[index] = SERVO_STATE_DETACHED;
  return true;
}

bool ServoControl::safe(uint8_t index) {
  if (index == 0xFF) {
    bool all_ok = true;
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      if (configured_[i]) all_ok = safe(i) && all_ok;
    }
    return all_ok;
  }
  if (index >= SERVO_COUNT || !configured_[index]) return false;
  return setAngle(index, SERVO_SAFE_DEG[index]);
}

bool ServoControl::command(const ServoCommandPayload &command) {
  if (command.servo_id > SERVO_COUNT) return false;
  const uint8_t first = command.servo_id == 0 ? 0 : static_cast<uint8_t>(command.servo_id - 1);
  const uint8_t last = command.servo_id == 0 ? static_cast<uint8_t>(SERVO_COUNT - 1) : first;
  bool all_ok = true;
  for (uint8_t i = first; i <= last; ++i) {
    bool ok = false;
    switch (command.command) {
      case SERVO_CMD_DIRECT_ANGLE:
        ok = setAngle(i, static_cast<float>(command.angle_cdeg) / 100.0f);
        break;
      case SERVO_CMD_PRESET_1:
        ok = applyPreset(i, 0);
        break;
      case SERVO_CMD_PRESET_2:
        ok = applyPreset(i, 1);
        break;
      case SERVO_CMD_PRESET_3:
        ok = applyPreset(i, 2);
        break;
      case SERVO_CMD_HOLD:
        ok = hold(i);
        break;
      case SERVO_CMD_DETACH:
        ok = detach(i);
        break;
      case SERVO_CMD_SAFE:
        ok = safe(i);
        break;
      default:
        ok = false;
        break;
    }
    all_ok = all_ok && ok;
  }
  return all_ok;
}

void ServoControl::update(uint32_t now_ms) {
  const uint32_t dt_ms = now_ms - last_update_ms_;
  if (dt_ms == 0) return;
  last_update_ms_ = now_ms;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (!configured_[i] || !attached_[i]) continue;
    const float delta = target_deg_[i] - position_deg_[i];
    if (fabsf(delta) <= 0.01f) {
      if (state_[i] != SERVO_STATE_AT_TARGET) state_[i] = SERVO_STATE_AT_TARGET;
      continue;
    }
    const float max_step = SERVO_MAX_SPEED_DEG_PER_S[i] * static_cast<float>(dt_ms) * 0.001f;
    if (fabsf(delta) <= max_step) {
      position_deg_[i] = target_deg_[i];
      state_[i] = SERVO_STATE_AT_TARGET;
    } else {
      position_deg_[i] += (delta > 0.0f ? max_step : -max_step);
      state_[i] = SERVO_STATE_MOVING;
    }
    writePosition(i);
  }
}

void ServoControl::fillStatus(uint32_t uptime_ms, ServoStatusPayload &status) const {
  status.timestamp_ms = uptime_ms;
  status.attached_mask = attached_mask_;
  status.fault_mask = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    status.position_deg[i] = position_deg_[i];
    status.target_deg[i] = target_deg_[i];
    status.state[i] = state_[i];
    if (!configured_[i]) status.fault_mask |= static_cast<uint8_t>(1u << i);
  }
}
