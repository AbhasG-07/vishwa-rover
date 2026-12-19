// Motor driver hardware abstraction layer.
//
// The rest of the firmware only talks to the MotorDriver interface. To support
// a different motor driver board, implement another subclass in
// motor_driver.cpp and select it in motor_driver.h / config.h. Pin mappings,
// PWM frequency, polarity and optional enable/fault pins stay in config.h.
#pragma once

#include <stdint.h>

class MotorDriver {
 public:
  virtual ~MotorDriver() {}
  // Configures pins in a safe, de-energised state. Must never energise a motor.
  virtual void begin() = 0;
  // logical_duty_permille is signed (-1000..1000), positive = drive forward.
  virtual void setOutput(uint8_t channel, int16_t logical_duty_permille) = 0;
  // Immediately removes drive from every channel.
  virtual void disableAll() = 0;
  // Samples optional driver fault outputs.
  virtual void updateFaults() = 0;
  // Bit i = channel i has the pins required by this driver.
  virtual uint8_t configuredMask() const = 0;
  // Bit i = channel i currently reports a hardware fault.
  virtual uint8_t faultMask() const = 0;
};

// Returns the process-wide driver selected by VISHWA_MOTOR_DRIVER_TYPE.
MotorDriver &getMotorDriver();
