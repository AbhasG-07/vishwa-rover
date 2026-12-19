/*
 * VISHWA rover - ESP32 science module (3 servos, 5 relay-switched pumps).
 *
 * Safety model:
 *  - setup() writes every relay to its inactive level BEFORE enabling outputs
 *    and places configured servos at their safe angles. Pumps are never pulsed.
 *  - Boot state is BOOT_SAFE. Normal servo/pump commands are accepted only in
 *    ACTIVE, which is entered by an explicit RESET_FAULT frame from the Pi.
 *  - Any valid frame refreshes the link watchdog. On timeout all pumps are
 *    switched OFF and servos move to their safe angles (configurable).
 *  - EMERGENCY_STOP latches, switches all pumps OFF immediately and commands
 *    safe servo angles. Latches clear only through RESET_FAULT; pumps always
 *    remain OFF after reset until a new explicit ON command arrives.
 *  - No delay() is used. Servo motion is a non-blocking trajectory generator.
 */

#include <Arduino.h>

#include "config.h"
#include "pump_control.h"
#include "serial_protocol.h"
#include "servo_control.h"

using namespace vishwa;
using namespace vishwa_config;

namespace {

FrameParser g_parser;
Frame g_rx;
ServoControl g_servos;
PumpControl g_pumps;

uint8_t g_state = STATE_BOOT_SAFE;
bool g_active = false;
bool g_estop_latched = false;
bool g_watchdog_latched = false;
bool g_link_ever_seen = false;
uint16_t g_tx_sequence = 0;
uint16_t g_rejected_commands = 0;

uint32_t g_boot_ms = 0;
uint32_t g_last_valid_frame_ms = 0;
uint32_t g_last_servo_update_ms = 0;
uint32_t g_last_status_ms = 0;
uint32_t g_last_heartbeat_ms = 0;
bool g_send_status_now = true;

bool elapsed(uint32_t now, uint32_t since, uint32_t interval) {
  return static_cast<uint32_t>(now - since) >= interval;
}

void deriveState() {
  uint8_t new_state;
  if (g_estop_latched) {
    new_state = STATE_ESTOP_LATCHED;
  } else if (g_watchdog_latched) {
    new_state = STATE_WATCHDOG_LATCHED;
  } else {
    new_state = g_active ? STATE_ACTIVE : STATE_BOOT_SAFE;
  }
  if (new_state != g_state) {
    g_state = new_state;
    g_send_status_now = true;
  }
}

void latchEmergencyStop() {
  g_estop_latched = true;
  g_active = false;
  // Pumps first: de-energise immediately, then move servos to safe positions.
  g_pumps.allOff();
  g_servos.safe(0xFF);
  deriveState();
  g_send_status_now = true;
}

void latchWatchdog() {
  if (g_watchdog_latched) return;
  g_watchdog_latched = true;
  g_active = false;
  g_pumps.allOff();
  if (SERVO_SAFE_ON_LINK_LOSS) g_servos.safe(0xFF);
  deriveState();
  g_send_status_now = true;
}

void protocolError() {
  if (g_rejected_commands < 65535) g_rejected_commands++;
}

void markValidFrame(uint32_t now) {
  g_link_ever_seen = true;
  g_last_valid_frame_ms = now;
  g_rejected_commands = 0;
}

bool sendFrame(uint8_t type, const uint8_t *payload, uint8_t payload_length) {
  uint8_t frame[MAX_FRAME_SIZE];
  const size_t length = encodeFrame(type, g_tx_sequence++, payload, payload_length, frame, sizeof(frame));
  if (length == 0) return false;
  if (Serial.availableForWrite() < static_cast<int>(length)) return false;
  Serial.write(frame, length);
  return true;
}

void sendServoStatus(uint32_t now) {
  ServoStatusPayload status{};
  g_servos.fillStatus(now - g_boot_ms, status);
  uint8_t payload[SERVO_STATUS_SIZE];
  const size_t length = encodeServoStatus(status, payload, sizeof(payload));
  if (length > 0) sendFrame(MSG_SERVO_STATUS, payload, static_cast<uint8_t>(length));
}

void sendPumpStatus(uint32_t now) {
  PumpStatusPayload status{};
  g_pumps.fillStatus(now - g_boot_ms, status);
  status.state = g_state;
  status.estop_latched = g_estop_latched ? 1 : 0;
  status.watchdog_latched = g_watchdog_latched ? 1 : 0;
  uint8_t payload[PUMP_STATUS_SIZE];
  const size_t length = encodePumpStatus(status, payload, sizeof(payload));
  if (length > 0) sendFrame(MSG_PUMP_STATUS, payload, static_cast<uint8_t>(length));
}

void sendHeartbeat(uint32_t now) {
  HeartbeatPayload heartbeat{};
  heartbeat.uptime_ms = now - g_boot_ms;
  heartbeat.state = g_state;
  uint8_t payload[HEARTBEAT_SIZE];
  const size_t length = encodeHeartbeat(heartbeat, payload, sizeof(payload));
  if (length > 0) sendFrame(MSG_HEARTBEAT, payload, static_cast<uint8_t>(length));
}

void handleResetFault(const ResetFaultPayload &reset, uint32_t now) {
  (void)now;
  if (reset.clear_estop) g_estop_latched = false;
  if (reset.clear_faults) g_watchdog_latched = false;

  // Defence in depth: a reset never energises a pump and never jumps servos to
  // a previously commanded position. Pumps stay OFF and servos stay safe until
  // fresh, explicit commands arrive in ACTIVE state.
  g_pumps.allOff();
  g_servos.safe(0xFF);

  if (!g_estop_latched && !g_watchdog_latched) {
    g_active = true;
  }
  deriveState();
  g_send_status_now = true;
}

void processFrame(const Frame &frame, uint32_t now) {
  switch (frame.type) {
    case MSG_SERVO_COMMAND: {
      ServoCommandPayload command{};
      if (!decodeServoCommand(frame.payload, frame.length, command)) {
        protocolError();
        return;
      }
      markValidFrame(now);
      if (g_state != STATE_ACTIVE) return;  // Latched or boot-safe: ignore motion.
      if (!g_servos.command(command)) {
        if (g_rejected_commands < 65535) g_rejected_commands++;
      }
      return;
    }

    case MSG_PUMP_COMMAND: {
      PumpCommandPayload command{};
      if (!decodePumpCommand(frame.payload, frame.length, command)) {
        protocolError();
        return;
      }
      markValidFrame(now);
      if (g_state != STATE_ACTIVE) return;  // Pumps must be OFF outside ACTIVE.
      if (!g_pumps.command(command)) {
        if (g_rejected_commands < 65535) g_rejected_commands++;
      }
      return;
    }

    case MSG_EMERGENCY_STOP: {
      EmergencyStopPayload emergency{};
      if (!decodeEmergencyStop(frame.payload, frame.length, emergency)) {
        protocolError();
        return;
      }
      markValidFrame(now);
      if (emergency.engage == 1) latchEmergencyStop();
      // engage == 0 is a no-op; only RESET_FAULT clears the latch.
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

    default:
      protocolError();
      return;
  }
}

}  // namespace

void setup() {
  // Highest priority: force relay outputs inactive before anything else.
  g_pumps.begin();
  // Servos are attached and commanded to their configured safe angles.
  g_servos.begin(millis());
  Serial.begin(SERIAL_BAUD);
  const uint32_t now = millis();
  g_boot_ms = now;
  g_last_valid_frame_ms = now;
  g_last_servo_update_ms = now;
  g_last_status_ms = now;
  g_last_heartbeat_ms = now;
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

  if (elapsed(now, g_last_servo_update_ms, SERVO_UPDATE_PERIOD_MS)) {
    g_last_servo_update_ms = now;
    g_servos.update(now);
  }

  if (g_link_ever_seen && !g_watchdog_latched && elapsed(now, g_last_valid_frame_ms, WATCHDOG_TIMEOUT_MS)) {
    latchWatchdog();
  }

  if (g_send_status_now || elapsed(now, g_last_status_ms, STATUS_PERIOD_MS)) {
    g_send_status_now = false;
    g_last_status_ms = now;
    sendServoStatus(now);
    sendPumpStatus(now);
  }

  if (elapsed(now, g_last_heartbeat_ms, HEARTBEAT_PERIOD_MS)) {
    g_last_heartbeat_ms = now;
    sendHeartbeat(now);
  }
}
