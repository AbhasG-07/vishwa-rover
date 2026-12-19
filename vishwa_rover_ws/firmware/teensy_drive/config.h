// VISHWA Teensy 4.1 drive-controller configuration.
//
// EVERY hardware-specific value lives here. Values marked PLACEHOLDER must be
// replaced from measurements / the actual hardware datasheet before connecting
// motors. The default profile intentionally selects the UNASSIGNED motor driver
// and disables encoders so the firmware builds, boots safely and reports
// "unconfigured" instead of energising unknown pins.
#pragma once

#include <stdint.h>

namespace vishwa_config {

// ---------------------------------------------------------------------------
// Firmware / serial
// ---------------------------------------------------------------------------
#define VISHWA_FIRMWARE_VERSION "1.0.0"
constexpr uint32_t SERIAL_BAUD = 115200;  // Must match teensy_bridge.yaml.

// ---------------------------------------------------------------------------
// Timing (all non-blocking; no delay() in the control loop)
// ---------------------------------------------------------------------------
constexpr uint32_t CONTROL_PERIOD_US = 5000;      // 200 Hz motor/encoder update.
constexpr uint32_t FEEDBACK_PERIOD_MS = 50;       // 20 Hz MOTOR_FEEDBACK.
constexpr uint32_t HEARTBEAT_PERIOD_MS = 100;     // 10 Hz HEARTBEAT.
constexpr uint32_t STATUS_PERIOD_MS = 100;        // 10 Hz MOTOR_STATUS.
constexpr uint16_t SERIAL_BYTES_PER_LOOP = 128;   // Bounded work per loop().

// Watchdog limits. The link watchdog is refreshed by ANY valid, fully validated
// frame. The motor-command timeout is refreshed only by a valid MOTOR_COMMAND.
constexpr uint16_t WATCHDOG_DEFAULT_MS = 250;
constexpr uint16_t WATCHDOG_MIN_MS = 50;
constexpr uint16_t WATCHDOG_MAX_MS = 2000;
constexpr uint16_t COMMAND_TIMEOUT_MS = 150;

// ---------------------------------------------------------------------------
// Motor driver selection / HAL
// ---------------------------------------------------------------------------
#define VISHWA_DRIVER_UNASSIGNED 0
#define VISHWA_DRIVER_PWM_DIR 1

// PLACEHOLDER: select VISHWA_DRIVER_PWM_DIR only after filling the pin tables
// below for your actual motor driver board. Other driver architectures can be
// added by implementing another MotorDriver subclass in motor_driver.cpp.
#define VISHWA_MOTOR_DRIVER_TYPE VISHWA_DRIVER_UNASSIGNED

// PLACEHOLDER pin tables. -1 means "not connected / not configured".
// PWM pin: hardware-PWM capable Teensy pin. DIR pin: direction input. EN pin:
// optional driver enable (use -1 if the driver has no enable pin).
constexpr int8_t PIN_MOTOR_PWM[6] = {-1, -1, -1, -1, -1, -1};
constexpr int8_t PIN_MOTOR_DIR[6] = {-1, -1, -1, -1, -1, -1};
constexpr int8_t PIN_MOTOR_EN[6] = {-1, -1, -1, -1, -1, -1};

// PLACEHOLDER: optional active-low fault outputs from the motor drivers.
// -1 disables fault sensing for that channel (the driver may still be damaged,
// so a physical E-stop in the driver enable/power circuit is still required).
constexpr int8_t PIN_MOTOR_FAULT[6] = {-1, -1, -1, -1, -1, -1};
constexpr bool MOTOR_FAULT_ACTIVE_LOW = true;

// PLACEHOLDER electrical polarity. Set true for a channel whose DIR/PWM wiring
// drives the wheel backwards for positive duty. Positive logical duty must
// always drive the wheel forward after this correction.
constexpr bool MOTOR_INVERT_DIRECTION[6] = {false, false, false, false, false, false};
// true: EN pin HIGH enables the driver; false: EN pin LOW enables the driver.
constexpr bool MOTOR_ENABLE_ACTIVE_HIGH = true;

constexpr uint32_t MOTOR_PWM_FREQUENCY_HZ = 20000;  // PLACEHOLDER: check driver datasheet.
constexpr uint8_t MOTOR_PWM_RESOLUTION_BITS = 10;   // 0..1023 duty resolution in the HAL.
constexpr int16_t MOTOR_MAX_DUTY_PERMILLE = 850;    // PLACEHOLDER: software duty cap, <=1000.
constexpr int16_t MOTOR_TARGET_RPM_LIMIT = 300;     // PLACEHOLDER: reject commands beyond this.

// PLACEHOLDER: optional closed-loop speed control using encoders. Leave false
// for open-loop feed-forward from the ROS motor controller. If true, tune Kp/Ki
// per motor and provide valid encoders for every channel.
constexpr bool MOTOR_CLOSED_LOOP_ENABLED = false;
constexpr float MOTOR_SPEED_KP[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
constexpr float MOTOR_SPEED_KI[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// ---------------------------------------------------------------------------
// Encoders
// ---------------------------------------------------------------------------
// PLACEHOLDER: counts per WHEEL revolution AFTER x4 quadrature decoding and
// INCLUDING gearbox ratio. Set 0 to disable/omit an encoder. Never invent this
// value: an incorrect number produces plausible but wrong odometry.
constexpr int32_t ENCODER_COUNTS_PER_WHEEL_REV[6] = {0, 0, 0, 0, 0, 0};
constexpr int8_t PIN_ENCODER_A[6] = {-1, -1, -1, -1, -1, -1};
constexpr int8_t PIN_ENCODER_B[6] = {-1, -1, -1, -1, -1, -1};
// true inverts the quadrature counting direction so forward motion gives +RPM.
constexpr bool ENCODER_INVERT_DIRECTION[6] = {false, false, false, false, false, false};
constexpr bool ENCODER_USE_PULLUP = true;  // Enable internal pull-ups for open-collector encoders.

// ---------------------------------------------------------------------------
// Optional hardware E-stop input (in addition to the mandatory physical E-stop
// wired into the motor-driver enable / power circuit).
// ---------------------------------------------------------------------------
constexpr bool ESTOP_INPUT_ENABLED = false;
constexpr int8_t PIN_ESTOP_INPUT = -1;
constexpr bool ESTOP_INPUT_ACTIVE_LOW = true;

// ---------------------------------------------------------------------------
// Default logical motor layout (documentation only; ROS wheel_sides controls
// kinematics). Motor index 0..2 = left front/middle/rear, 3..5 = right.
// ---------------------------------------------------------------------------
constexpr uint8_t EXPECTED_ALL_MOTORS_MASK = 0x3F;

}  // namespace vishwa_config
