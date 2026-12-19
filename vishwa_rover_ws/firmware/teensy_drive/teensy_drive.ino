/*
 * VISHWA rover - Teensy 4.1 six-motor drive controller.
 *
 * Safety model:
 *  - Boots in BOOT_SAFE with every motor output de-energised.
 *  - A valid zero MOTOR_COMMAND (enable_mask == 0, all target RPM == 0) is
 *    required before the controller enters ACTIVE. The first non-zero command
 *    is then accepted.
 *  - Any valid frame refreshes the link watchdog. Only MOTOR_COMMAND refreshes
 *    the independent motor-command timeout. Either timeout latches a stop and
 *    de-energises all outputs.
 *  - EMERGENCY_STOP and hardware E-stop/fault inputs latch a stop immediately.
 *  - Latched stops clear only through an explicit RESET_FAULT frame (sent by
 *    the Raspberry Pi only after the operator's confirmed reset request), and
 *    only if the physical condition is no longer present. The controller always
 *    returns to BOOT_SAFE, never directly to ACTIVE.
 *
 * No delay() is used in setup() or loop(). All timing is millis()/micros()
 * based and serial parsing is incremental.
 */

#include <Arduino.h>

#include "config.h"
#include "encoder.h"
#include "motor_driver.h"
#include "serial_protocol.h"

using namespace vishwa;
using namespace vishwa_config;

namespace {

FrameParser g_parser;
Frame g_rx;
MotorDriver *g_driver = nullptr;
EncoderBank g_encoders;

uint8_t g_state = STATE_BOOT_SAFE;
uint8_t g_fault_flags = 0;
bool g_active = false;
bool g_link_ever_seen = false;
uint16_t g_watchdog_ms = WATCHDOG_DEFAULT_MS;
uint16_t g_tx_sequence = 0;
uint16_t g_last_good_seq = 0;
uint16_t g_consecutive_errors = 0;
uint16_t g_last_command_age_ms = 0;

uint32_t g_boot_ms = 0;
uint32_t g_last_valid_frame_ms = 0;
uint32_t g_last_command_ms = 0;
uint32_t g_last_control_us = 0;
uint32_t g_last_feedback_ms = 0;
uint32_t g_last_status_ms = 0;
uint32_t g_last_heartbeat_ms = 0;
bool g_send_status_now = true;

MotorCommand g_command{};
int16_t g_measured_rpm[6] = {0, 0, 0, 0, 0, 0};
int32_t g_encoder_counts[6] = {0, 0, 0, 0, 0, 0};
int16_t g_applied_duty[6] = {0, 0, 0, 0, 0, 0};
float g_speed_integral[6] = {0, 0, 0, 0, 0, 0};
uint8_t g_encoder_valid_mask = 0;
uint8_t g_enabled_mask = 0;

bool elapsed(uint32_t now, uint32_t since, uint32_t interval) {
  return static_cast<uint32_t>(now - since) >= interval;
}

bool physicalEstopActive() {
  if (!ESTOP_INPUT_ENABLED || PIN_ESTOP_INPUT < 0) return false;
  const bool high = digitalRead(PIN_ESTOP_INPUT) == HIGH;
  return ESTOP_INPUT_ACTIVE_LOW ? !high : high;
}

bool driverFullyConfigured() {
  if (g_driver == nullptr) return false;
  if (g_driver->configuredMask() != EXPECTED_ALL_MOTORS_MASK) return false;
  if (MOTOR_CLOSED_LOOP_ENABLED && g_encoders.configuredMask() != EXPECTED_ALL_MOTORS_MASK) return false;
  return true;
}

void updateUnconfiguredFlag() {
  if (!driverFullyConfigured()) {
    g_fault_flags |= FAULT_DRIVER_UNCONFIGURED;
  } else {
    g_fault_flags &= static_cast<uint8_t>(~FAULT_DRIVER_UNCONFIGURED);
  }
}

void stopOutputs() {
  if (g_driver != nullptr) g_driver->disableAll();
  g_enabled_mask = 0;
  for (uint8_t i = 0; i < 6; ++i) {
    g_applied_duty[i] = 0;
    g_speed_integral[i] = 0.0f;
  }
}

void deriveState() {
  uint8_t new_state;
  if (g_fault_flags & FAULT_ESTOP) {
    new_state = STATE_ESTOP_LATCHED;
  } else if (g_fault_flags & FAULT_DRIVER_FAULT) {
    new_state = STATE_DRIVER_FAULT;
  } else if (g_fault_flags & FAULT_WATCHDOG) {
    new_state = STATE_WATCHDOG_LATCHED;
  } else {
    new_state = g_active ? STATE_ACTIVE : STATE_BOOT_SAFE;
  }
  if (new_state != g_state) {
    g_state = new_state;
    g_send_status_now = true;
  }
}

void latchStop(uint8_t fault_bit) {
  g_fault_flags |= fault_bit;
  g_active = false;
  stopOutputs();
  deriveState();
  g_send_status_now = true;
}

void protocolError() {
  if (g_consecutive_errors < 65535) g_consecutive_errors++;
  g_fault_flags |= FAULT_INVALID_COMMAND;
  g_send_status_now = true;
}

void markValidFrame(uint32_t now) {
  g_link_ever_seen = true;
  g_last_valid_frame_ms = now;
  g_consecutive_errors = 0;
  g_fault_flags &= static_cast<uint8_t>(~FAULT_INVALID_COMMAND);
}

bool sendFrame(uint8_t type, const uint8_t *payload, uint8_t payload_length) {
  uint8_t frame[MAX_FRAME_SIZE];
  const size_t length = encodeFrame(type, g_tx_sequence++, payload, payload_length, frame, sizeof(frame));
  if (length == 0) return false;
  // Never block the control loop waiting for USB serial buffer space. Periodic
  // telemetry is simply retried on the next period.
  if (Serial.availableForWrite() < static_cast<int>(length)) return false;
  Serial.write(frame, length);
  return true;
}

void sendMotorStatus(uint32_t now) {
  MotorStatusPayload status{};
  status.uptime_ms = now - g_boot_ms;
  status.state = g_state;
  status.enabled_mask = g_enabled_mask;
  status.fault_mask = g_fault_flags;
  status.configured_mask = g_driver != nullptr ? g_driver->configuredMask() : 0;
  const uint32_t age = now - g_last_command_ms;
  status.command_age_ms = static_cast<uint16_t>(age > 65535UL ? 65535UL : age);
  status.watchdog_timeout_ms = g_watchdog_ms;
  status.command_timeout_ms = COMMAND_TIMEOUT_MS;
  status.consecutive_errors = g_consecutive_errors;
  status.last_good_seq = g_last_good_seq;
  uint16_t remaining = 0;
  if (g_link_ever_seen) {
    const uint32_t since = now - g_last_valid_frame_ms;
    remaining = since >= g_watchdog_ms ? 0 : static_cast<uint16_t>(g_watchdog_ms - since);
  }
  status.watchdog_remaining_ms = remaining;

  uint8_t payload[MOTOR_STATUS_SIZE];
  const size_t length = encodeMotorStatus(status, payload, sizeof(payload));
  if (length > 0) sendFrame(MSG_MOTOR_STATUS, payload, static_cast<uint8_t>(length));
  (void)g_last_command_age_ms;
}

void sendHeartbeat(uint32_t now) {
  HeartbeatPayload heartbeat{};
  heartbeat.uptime_ms = now - g_boot_ms;
  heartbeat.state = g_state;
  uint8_t payload[HEARTBEAT_SIZE];
  const size_t length = encodeHeartbeat(heartbeat, payload, sizeof(payload));
  if (length > 0) sendFrame(MSG_HEARTBEAT, payload, static_cast<uint8_t>(length));
}

void sendFeedback(uint32_t now) {
  MotorFeedback feedback{};
  feedback.timestamp_ms = now - g_boot_ms;
  for (uint8_t i = 0; i < 6; ++i) {
    feedback.measured_rpm[i] = g_measured_rpm[i];
    feedback.encoder_counts[i] = g_encoder_counts[i];
    feedback.applied_duty_permille[i] = g_applied_duty[i];
  }
  feedback.encoder_valid_mask = g_encoder_valid_mask;
  feedback.enabled_mask = g_enabled_mask;
  uint8_t payload[MOTOR_FEEDBACK_SIZE];
  const size_t length = encodeMotorFeedback(feedback, payload, sizeof(payload));
  if (length > 0) sendFrame(MSG_MOTOR_FEEDBACK, payload, static_cast<uint8_t>(length));
}

void handleResetFault(const ResetFaultPayload &reset, uint32_t now) {
  if (reset.clear_estop) {
    if (!physicalEstopActive() && !(ESTOP_INPUT_ENABLED && PIN_ESTOP_INPUT < 0)) {
      g_fault_flags &= static_cast<uint8_t>(~FAULT_ESTOP);
    }
  }
  if (reset.clear_faults) {
    // A driver fault that is still asserted must never be clearable.
    if (g_driver != nullptr) {
      g_driver->updateFaults();
      if (g_driver->faultMask() == 0) {
        g_fault_flags &= static_cast<uint8_t>(~(FAULT_WATCHDOG | FAULT_DRIVER_FAULT));
      }
    }
  }
  updateUnconfiguredFlag();
  const bool latched = (g_fault_flags & (FAULT_ESTOP | FAULT_DRIVER_FAULT | FAULT_WATCHDOG)) != 0;
  if (!latched) {
    // Always return to BOOT_SAFE. A new valid zero command is required before
    // any non-zero command can be accepted.
    g_active = false;
    stopOutputs();
    g_last_command_ms = now;
  }
  deriveState();
  g_send_status_now = true;
}

void processFrame(const Frame &frame, uint32_t now) {
  switch (frame.type) {
    case MSG_MOTOR_COMMAND: {
      MotorCommand command{};
      if (!decodeMotorCommand(frame.payload, frame.length, command)) {
        protocolError();
        return;
      }
      for (uint8_t i = 0; i < 6; ++i) {
        const int32_t rpm = command.target_rpm[i];
        if (rpm > MOTOR_TARGET_RPM_LIMIT || rpm < -MOTOR_TARGET_RPM_LIMIT) {
          protocolError();
          return;
        }
      }
      markValidFrame(now);
      g_last_good_seq = frame.sequence;
      if (g_state == STATE_ESTOP_LATCHED || g_state == STATE_DRIVER_FAULT || g_state == STATE_WATCHDOG_LATCHED) {
        return;  // Latched: commands are ignored until RESET_FAULT.
      }
      if (g_state == STATE_BOOT_SAFE) {
        // Arm only on an explicit, fully validated zero command and only when
        // the hardware is fully configured. The real command follows later.
        bool all_zero = (command.enable_mask == 0);
        for (uint8_t i = 0; i < 6; ++i) {
          if (command.target_rpm[i] != 0 || command.duty_permille[i] != 0) all_zero = false;
        }
        if (all_zero && driverFullyConfigured()) {
          g_command = command;
          g_last_command_ms = now;
          g_active = true;
          deriveState();
        }
        return;
      }
      // STATE_ACTIVE
      g_command = command;
      g_last_command_ms = now;
      return;
    }

    case MSG_EMERGENCY_STOP: {
      EmergencyStopPayload emergency{};
      if (!decodeEmergencyStop(frame.payload, frame.length, emergency)) {
        protocolError();
        return;
      }
      markValidFrame(now);
      if (emergency.engage == 1) {
        latchStop(FAULT_ESTOP);
      }
      // engage == 0 is a no-op. Release requires RESET_FAULT.
      return;
    }

    case MSG_RESET_FAULT: {
      ResetFaultPayload reset{};
      if (!decodeResetFault(frame.payload, frame.length, reset)) {
        protocolError();
        return;
      }
      markValidFrame(now);
      handleResetFault(reset, now);
      return;
    }

    case MSG_HEARTBEAT: {
      HeartbeatPayload heartbeat{};
      if (!decodeHeartbeat(frame.payload, frame.length, heartbeat)) {
        protocolError();
        return;
      }
      markValidFrame(now);
      return;
    }

    case MSG_CONFIGURATION: {
      ConfigurationPayload configuration{};
      if (!decodeConfiguration(frame.payload, frame.length, configuration)) {
        protocolError();
        return;
      }
      if (configuration.opcode == CONFIG_OPCODE_GET_INFO) {
        markValidFrame(now);
        g_send_status_now = true;
      } else if (configuration.opcode == CONFIG_OPCODE_SET_WATCHDOG_MS) {
        if (configuration.value < WATCHDOG_MIN_MS || configuration.value > WATCHDOG_MAX_MS) {
          protocolError();
          return;
        }
        markValidFrame(now);
        g_watchdog_ms = configuration.value;
        g_send_status_now = true;
      } else {
        protocolError();
      }
      return;
    }

    default:
      // Unknown type: valid CRC is not enough to refresh the watchdog.
      protocolError();
      return;
  }
}

void updateHardwareInputs() {
  if (ESTOP_INPUT_ENABLED && physicalEstopActive()) {
    if (!(g_fault_flags & FAULT_ESTOP)) latchStop(FAULT_ESTOP);
  }
  if (g_driver != nullptr) {
    g_driver->updateFaults();
    if (g_driver->faultMask() != 0 && !(g_fault_flags & FAULT_DRIVER_FAULT)) {
      latchStop(FAULT_DRIVER_FAULT);
    }
  }
}

void checkWatchdogs(uint32_t now) {
  if (!g_active) return;
  if (!g_link_ever_seen || elapsed(now, g_last_valid_frame_ms, g_watchdog_ms)) {
    latchStop(FAULT_WATCHDOG);
    return;
  }
  if (elapsed(now, g_last_command_ms, COMMAND_TIMEOUT_MS)) {
    latchStop(FAULT_WATCHDOG);
  }
}

void applyControl(float dt_s) {
  if (!g_active) return;
  g_enabled_mask = g_command.enable_mask;
  for (uint8_t i = 0; i < 6; ++i) {
    float duty = 0.0f;
    if (g_command.enable_mask & (1u << i)) {
      duty = static_cast<float>(g_command.duty_permille[i]);
      if (MOTOR_CLOSED_LOOP_ENABLED) {
        if (g_encoder_valid_mask & (1u << i)) {
          const float error = static_cast<float>(g_command.target_rpm[i]) - static_cast<float>(g_measured_rpm[i]);
          g_speed_integral[i] += MOTOR_SPEED_KI[i] * error * dt_s;
          if (g_speed_integral[i] > 500.0f) g_speed_integral[i] = 500.0f;
          if (g_speed_integral[i] < -500.0f) g_speed_integral[i] = -500.0f;
          duty += MOTOR_SPEED_KP[i] * error + g_speed_integral[i];
        } else {
          duty = 0.0f;  // Closed-loop mode requires a valid encoder.
        }
      }
    } else {
      g_speed_integral[i] = 0.0f;
    }
    if (duty > static_cast<float>(MOTOR_MAX_DUTY_PERMILLE)) duty = static_cast<float>(MOTOR_MAX_DUTY_PERMILLE);
    if (duty < -static_cast<float>(MOTOR_MAX_DUTY_PERMILLE)) duty = -static_cast<float>(MOTOR_MAX_DUTY_PERMILLE);
    const int16_t applied = static_cast<int16_t>(duty >= 0.0f ? duty + 0.5f : duty - 0.5f);
    g_applied_duty[i] = applied;
    g_driver->setOutput(i, applied);
  }
}

}  // namespace

void setup() {
  g_driver = &getMotorDriver();
  // Driver begins in a safe de-energised state before serial or timers start.
  g_driver->begin();
  stopOutputs();
  for (uint8_t i = 0; i < 6; ++i) {
    g_measured_rpm[i] = 0;
    g_encoder_counts[i] = 0;
  }
  if (ESTOP_INPUT_ENABLED && PIN_ESTOP_INPUT >= 0) {
    pinMode(PIN_ESTOP_INPUT, ESTOP_INPUT_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
  }
  g_encoders.begin();
  Serial.begin(SERIAL_BAUD);
  const uint32_t now = millis();
  g_boot_ms = now;
  g_last_valid_frame_ms = now;
  g_last_command_ms = now;
  g_last_control_us = micros();
  g_last_feedback_ms = now;
  g_last_status_ms = now;
  g_last_heartbeat_ms = now;
  updateUnconfiguredFlag();
  g_state = STATE_BOOT_SAFE;
  g_send_status_now = true;
}

void loop() {
  for (uint16_t budget = SERIAL_BYTES_PER_LOOP; budget > 0 && Serial.available() > 0; --budget) {
    const int value = Serial.read();
    if (value < 0) break;
    if (g_parser.feedByte(static_cast<uint8_t>(value), g_rx)) {
      processFrame(g_rx, millis());
    }
  }

  uint32_t now = millis();
  const uint32_t now_us = micros();
  if (static_cast<uint32_t>(now_us - g_last_control_us) >= CONTROL_PERIOD_US) {
    const uint32_t elapsed_us = now_us - g_last_control_us;
    // Do not burst-catch-up after a long stall; keep a stable phase instead.
    if (elapsed_us > CONTROL_PERIOD_US * 4U) {
      g_last_control_us = now_us;
    } else {
      g_last_control_us += CONTROL_PERIOD_US;
    }
    updateHardwareInputs();
    checkWatchdogs(now);
    if (g_active) {
      applyControl(static_cast<float>(CONTROL_PERIOD_US) * 1.0e-6f);
    }
  }

  if (elapsed(now, g_last_feedback_ms, FEEDBACK_PERIOD_MS)) {
    g_last_feedback_ms = now;
    // updateSpeeds snapshots the ISR counters atomically once per period.
    g_encoder_valid_mask = g_encoders.updateSpeeds(now, g_measured_rpm, g_encoder_counts);
    sendFeedback(now);
  }

  if (g_send_status_now || elapsed(now, g_last_status_ms, STATUS_PERIOD_MS)) {
    g_send_status_now = false;
    g_last_status_ms = now;
    sendMotorStatus(now);
  }

  if (elapsed(now, g_last_heartbeat_ms, HEARTBEAT_PERIOD_MS)) {
    g_last_heartbeat_ms = now;
    sendHeartbeat(now);
  }
}
