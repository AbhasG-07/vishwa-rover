#include "motor_driver.h"

#include <Arduino.h>

#include "config.h"

using namespace vishwa_config;

namespace {

bool validPin(int8_t pin) { return pin >= 0 && pin < 255; }

class UnassignedMotorDriver : public MotorDriver {
 public:
  void begin() override {}
  void setOutput(uint8_t, int16_t) override {}
  void disableAll() override {}
  void updateFaults() override {}
  uint8_t configuredMask() const override { return 0; }
  uint8_t faultMask() const override { return 0; }
};

// Generic PWM + DIR (+ optional EN, optional FAULT) motor driver HAL.
// Examples: BTS7960-style modules, Cytron MDD10A-style modules, many H-bridge
// boards. This is an abstraction, NOT a claim that a particular driver model
// is installed. Confirm logic levels, PWM frequency, enable polarity and fault
// output behaviour from the actual driver datasheet before selecting it.
class PwmDirMotorDriver : public MotorDriver {
 public:
  void begin() override {
    configured_mask_ = 0;
    fault_mask_ = 0;
    analogWriteResolution(MOTOR_PWM_RESOLUTION_BITS);
    for (uint8_t i = 0; i < 6; ++i) {
      const bool ok = validPin(PIN_MOTOR_PWM[i]) && validPin(PIN_MOTOR_DIR[i]);
      if (ok) configured_mask_ |= static_cast<uint8_t>(1u << i);

      if (validPin(PIN_MOTOR_DIR[i])) {
        digitalWrite(PIN_MOTOR_DIR[i], LOW);  // Safe level before output enable.
        pinMode(PIN_MOTOR_DIR[i], OUTPUT);
      }
      if (validPin(PIN_MOTOR_EN[i])) {
        digitalWrite(PIN_MOTOR_EN[i], enableLevel(false));
        pinMode(PIN_MOTOR_EN[i], OUTPUT);
      }
      if (validPin(PIN_MOTOR_PWM[i])) {
        pinMode(PIN_MOTOR_PWM[i], OUTPUT);
        analogWriteFrequency(PIN_MOTOR_PWM[i], MOTOR_PWM_FREQUENCY_HZ);
        analogWrite(PIN_MOTOR_PWM[i], 0);
      }
      if (validPin(PIN_MOTOR_FAULT[i])) {
        pinMode(PIN_MOTOR_FAULT[i], MOTOR_FAULT_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
      }
    }
  }

  void setOutput(uint8_t channel, int16_t logical_duty_permille) override {
    if (channel >= 6 || !(configured_mask_ & (1u << channel))) return;
    int32_t duty = logical_duty_permille;
    if (duty > 1000) duty = 1000;
    if (duty < -1000) duty = -1000;
    if (MOTOR_INVERT_DIRECTION[channel]) duty = -duty;

    const bool forward = duty >= 0;
    const uint32_t magnitude = static_cast<uint32_t>(duty >= 0 ? duty : -duty);
    // PWM full scale is (2^bits - 1). Round to nearest count.
    const uint32_t full_scale = (1UL << MOTOR_PWM_RESOLUTION_BITS) - 1UL;
    const uint32_t compare = (magnitude * full_scale + 500UL) / 1000UL;

    digitalWrite(PIN_MOTOR_DIR[channel], forward ? HIGH : LOW);
    analogWrite(PIN_MOTOR_PWM[channel], static_cast<int>(compare));
    if (validPin(PIN_MOTOR_EN[channel])) {
      digitalWrite(PIN_MOTOR_EN[channel], enableLevel(magnitude > 0));
    }
  }

  void disableAll() override {
    for (uint8_t i = 0; i < 6; ++i) {
      if (!(configured_mask_ & (1u << i))) continue;
      analogWrite(PIN_MOTOR_PWM[i], 0);
      digitalWrite(PIN_MOTOR_DIR[i], LOW);
      if (validPin(PIN_MOTOR_EN[i])) {
        digitalWrite(PIN_MOTOR_EN[i], enableLevel(false));
      }
    }
    fault_mask_ = 0;
  }

  void updateFaults() override {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 6; ++i) {
      const int8_t pin = PIN_MOTOR_FAULT[i];
      if (!validPin(pin)) continue;
      const bool level = digitalRead(pin) == HIGH;
      const bool active = MOTOR_FAULT_ACTIVE_LOW ? !level : level;
      if (active) mask |= static_cast<uint8_t>(1u << i);
    }
    fault_mask_ = mask;
  }

  uint8_t configuredMask() const override { return configured_mask_; }
  uint8_t faultMask() const override { return fault_mask_; }

 private:
  static int enableLevel(bool enabled) {
    const bool high = MOTOR_ENABLE_ACTIVE_HIGH ? enabled : !enabled;
    return high ? HIGH : LOW;
  }

  uint8_t configured_mask_ = 0;
  uint8_t fault_mask_ = 0;
};

}  // namespace

MotorDriver &getMotorDriver() {
#if VISHWA_MOTOR_DRIVER_TYPE == VISHWA_DRIVER_PWM_DIR
  static PwmDirMotorDriver driver;
#else
  static UnassignedMotorDriver driver;
#endif
  return driver;
}
