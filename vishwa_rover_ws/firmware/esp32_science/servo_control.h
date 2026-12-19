// Non-blocking three-channel servo control using the ESP32 LEDC peripheral.
// No Servo library dependency is required. A trajectory generator slews the
// commanded pulse width at a configured maximum speed, so loop() never blocks
// while a servo travels to its target.
#pragma once

#include <stdint.h>

#include "serial_protocol.h"

class ServoControl {
 public:
  void begin(uint32_t now_ms);
  // Returns false for an unconfigured channel, out-of-limit angle or detached hold.
  bool command(const vishwa::ServoCommandPayload &command);
  bool setAngle(uint8_t index, float angle_deg);
  bool applyPreset(uint8_t index, uint8_t preset_index);  // preset_index 0..2
  bool hold(uint8_t index);
  bool detach(uint8_t index);
  // index == 0xFF means all servos.
  bool safe(uint8_t index);
  void update(uint32_t now_ms);
  void fillStatus(uint32_t uptime_ms, vishwa::ServoStatusPayload &status) const;
  uint8_t configuredMask() const { return configured_mask_; }
  uint8_t attachedMask() const { return attached_mask_; }

 private:
  bool attachPin(uint8_t index);
  void writePosition(uint8_t index);
  bool setTarget(uint8_t index, float angle_deg);

  bool configured_[vishwa::SERVO_COUNT] = {false, false, false};
  bool attached_[vishwa::SERVO_COUNT] = {false, false, false};
  float position_deg_[vishwa::SERVO_COUNT] = {0.0f, 0.0f, 0.0f};
  float target_deg_[vishwa::SERVO_COUNT] = {0.0f, 0.0f, 0.0f};
  uint8_t state_[vishwa::SERVO_COUNT] = {
      vishwa::SERVO_STATE_UNCONFIGURED,
      vishwa::SERVO_STATE_UNCONFIGURED,
      vishwa::SERVO_STATE_UNCONFIGURED,
  };
  uint8_t configured_mask_ = 0;
  uint8_t attached_mask_ = 0;
  uint32_t last_update_ms_ = 0;
};
