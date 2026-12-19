// Host-side protocol tests for the ESP32 science firmware (no Arduino needed).
// Build: g++ -std=c++17 -Wall -Wextra -I.. test_protocol.cpp ../serial_protocol.cpp -o esp32_protocol_test
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "serial_protocol.h"

using namespace vishwa;

int main() {
  const uint8_t vector[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  assert(crc16CcittFalse(vector, 9) == 0x29B1);

  uint8_t frame[MAX_FRAME_SIZE];
  FrameParser parser;
  Frame parsed{};

  ServoCommandPayload servo{2, SERVO_CMD_DIRECT_ANGLE, 12345};
  uint8_t payload[MAX_PAYLOAD];
  assert(encodeServoCommand(servo, payload, sizeof(payload)) == SERVO_COMMAND_SIZE);
  const size_t len = encodeFrame(MSG_SERVO_COMMAND, 0xABCD, payload, SERVO_COMMAND_SIZE, frame, sizeof(frame));
  assert(len == HEADER_SIZE + SERVO_COMMAND_SIZE + CRC_SIZE);
  assert(frame[0] == 0xAA && frame[1] == 0x55 && frame[2] == 1 && frame[3] == MSG_SERVO_COMMAND);
  bool got = false;
  for (size_t i = 0; i < len; ++i) got = parser.feedByte(frame[i], parsed) || got;
  assert(got && parsed.type == MSG_SERVO_COMMAND && parsed.sequence == 0xABCD);
  ServoCommandPayload servo_out{};
  assert(decodeServoCommand(parsed.payload, parsed.length, servo_out));
  assert(servo_out.servo_id == 2 && servo_out.command == SERVO_CMD_DIRECT_ANGLE && servo_out.angle_cdeg == 12345);

  // Servo command validation.
  uint8_t bad[4] = {4, 0, 0, 0};
  assert(!decodeServoCommand(bad, 4, servo_out));  // servo id 4
  bad[0] = 1; bad[1] = 7;
  assert(!decodeServoCommand(bad, 4, servo_out));  // command 7
  bad[1] = SERVO_CMD_DIRECT_ANGLE; bad[2] = 0x15; bad[3] = 0x47;  // 18213 = 182.13 deg
  assert(!decodeServoCommand(bad, 4, servo_out));
  assert(!decodeServoCommand(bad, 3, servo_out));
  bad[2] = 0x10; bad[3] = 0x27;  // 10000 = 100.00 deg
  assert(decodeServoCommand(bad, 4, servo_out));

  // Servo status floats and masks.
  ServoStatusPayload servo_status{};
  servo_status.timestamp_ms = 0x01020304;
  servo_status.attached_mask = 0x07;
  servo_status.fault_mask = 0x00;
  for (uint8_t i = 0; i < 3; ++i) {
    servo_status.position_deg[i] = 10.5f + i * 45.25f;
    servo_status.target_deg[i] = 170.0f - i * 10.0f;
    servo_status.state[i] = static_cast<uint8_t>(SERVO_STATE_MOVING + i);
  }
  assert(encodeServoStatus(servo_status, payload, sizeof(payload)) == SERVO_STATUS_SIZE);
  ServoStatusPayload servo_status_out{};
  assert(decodeServoStatus(payload, SERVO_STATUS_SIZE, servo_status_out));
  assert(servo_status_out.timestamp_ms == servo_status.timestamp_ms);
  for (uint8_t i = 0; i < 3; ++i) {
    assert(fabsf(servo_status_out.position_deg[i] - servo_status.position_deg[i]) < 1e-6f);
    assert(fabsf(servo_status_out.target_deg[i] - servo_status.target_deg[i]) < 1e-6f);
    assert(servo_status_out.state[i] == servo_status.state[i]);
  }
  assert(servo_status_out.attached_mask == 0x07 && servo_status_out.fault_mask == 0);

  // Pump commands.
  PumpCommandPayload pump{5, PUMP_ACTION_ON};
  assert(encodePumpCommand(pump, payload, sizeof(payload)) == PUMP_COMMAND_SIZE);
  PumpCommandPayload pump_out{};
  assert(decodePumpCommand(payload, 2, pump_out) && pump_out.pump_id == 5 && pump_out.action == PUMP_ACTION_ON);
  PumpCommandPayload all_off{0, PUMP_ACTION_ALL_OFF};
  assert(encodePumpCommand(all_off, payload, sizeof(payload)) == 2);
  assert(decodePumpCommand(payload, 2, pump_out) && pump_out.action == PUMP_ACTION_ALL_OFF);
  const uint8_t bad_pump_1[] = {0, PUMP_ACTION_ON};
  const uint8_t bad_pump_2[] = {6, PUMP_ACTION_OFF};
  const uint8_t bad_pump_3[] = {1, 3};
  assert(!decodePumpCommand(bad_pump_1, 2, pump_out));
  assert(!decodePumpCommand(bad_pump_2, 2, pump_out));
  assert(!decodePumpCommand(bad_pump_3, 2, pump_out));

  // Pump status.
  PumpStatusPayload pump_status{};
  pump_status.timestamp_ms = 99999;
  pump_status.on_mask = 0x05;
  pump_status.relay_mask = 0x05;
  pump_status.fault_mask = 0x0A;
  pump_status.configured_mask = 0x1F;
  pump_status.state = STATE_ESTOP_LATCHED;
  pump_status.estop_latched = 1;
  pump_status.watchdog_latched = 0;
  assert(encodePumpStatus(pump_status, payload, sizeof(payload)) == PUMP_STATUS_SIZE);
  PumpStatusPayload pump_status_out{};
  assert(decodePumpStatus(payload, PUMP_STATUS_SIZE, pump_status_out));
  assert(pump_status_out.timestamp_ms == 99999 && pump_status_out.on_mask == 0x05);
  assert(pump_status_out.relay_mask == 0x05 && pump_status_out.fault_mask == 0x0A);
  assert(pump_status_out.configured_mask == 0x1F && pump_status_out.state == STATE_ESTOP_LATCHED);
  assert(pump_status_out.estop_latched == 1 && pump_status_out.watchdog_latched == 0);

  // Emergency stop, reset and heartbeat.
  EmergencyStopPayload estop{1};
  assert(encodeEmergencyStop(estop, payload, sizeof(payload)) == 1);
  EmergencyStopPayload estop_out{};
  assert(decodeEmergencyStop(payload, 1, estop_out) && estop_out.engage == 1);
  payload[0] = 2;
  assert(!decodeEmergencyStop(payload, 1, estop_out));

  ResetFaultPayload reset{1, 1};
  assert(encodeResetFault(reset, payload, sizeof(payload)) == 2);
  ResetFaultPayload reset_out{};
  assert(decodeResetFault(payload, 2, reset_out) && reset_out.clear_estop == 1 && reset_out.clear_faults == 1);

  HeartbeatPayload heartbeat{12345, STATE_ACTIVE};
  assert(encodeHeartbeat(heartbeat, payload, sizeof(payload)) == HEARTBEAT_SIZE);
  HeartbeatPayload heartbeat_out{};
  assert(decodeHeartbeat(payload, 8, heartbeat_out) && heartbeat_out.uptime_ms == 12345 && heartbeat_out.state == STATE_ACTIVE);

  // Corrupted CRC + resync + split marker.
  uint8_t corrupt[MAX_FRAME_SIZE];
  const size_t corrupt_len = encodeFrame(MSG_PUMP_COMMAND, 1, bad_pump_1, 2, corrupt, sizeof(corrupt));
  corrupt[HEADER_SIZE + 1] ^= 0x40;
  FrameParser resync;
  got = false;
  for (size_t i = 0; i < corrupt_len; ++i) got = resync.feedByte(corrupt[i], parsed) || got;
  assert(!got && resync.crcErrors() >= 1);
  const size_t good_len = encodeFrame(MSG_HEARTBEAT, 77, nullptr, 0, frame, sizeof(frame));
  got = false;
  for (size_t i = 0; i < good_len; ++i) got = resync.feedByte(frame[i], parsed) || got;
  assert(got && parsed.type == MSG_HEARTBEAT && parsed.sequence == 77 && parsed.length == 0);

  FrameParser split;
  got = false;
  for (size_t i = 0; i < good_len; ++i) {
    got = split.feedByte(i == 0 ? 0xAA : (i == 1 ? 0x55 : frame[i]), parsed) || got;
  }
  assert(got);

  std::printf("esp32_science host protocol tests: PASS\n");
  return 0;
}
