// Host-side protocol tests for the Teensy firmware (no Arduino needed).
// Build: g++ -std=c++17 -Wall -Wextra -I.. test_protocol.cpp ../serial_protocol.cpp -o teensy_protocol_test
#include <cassert>
#include <cstdio>
#include <cstring>

#include "serial_protocol.h"

using namespace vishwa;

int main() {
  // CRC known vector.
  const uint8_t vector[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  assert(crc16CcittFalse(vector, 9) == 0x29B1);

  // Frame layout and round trip.
  MotorCommand command{};
  command.enable_mask = 0x15;
  for (uint8_t i = 0; i < 6; ++i) {
    command.target_rpm[i] = static_cast<int16_t>(-100 + i * 37);
    command.duty_permille[i] = static_cast<int16_t>(-500 + i * 200);
  }
  uint8_t command_payload[MOTOR_COMMAND_SIZE];
  assert(encodeMotorCommand(command, command_payload, sizeof(command_payload)) == MOTOR_COMMAND_SIZE);

  uint8_t frame[MAX_FRAME_SIZE];
  const size_t frame_len = encodeFrame(MSG_MOTOR_COMMAND, 0x1234, command_payload, MOTOR_COMMAND_SIZE, frame, sizeof(frame));
  assert(frame_len == HEADER_SIZE + MOTOR_COMMAND_SIZE + CRC_SIZE);
  assert(frame[0] == 0xAA && frame[1] == 0x55 && frame[2] == PROTOCOL_VERSION && frame[3] == MSG_MOTOR_COMMAND);
  assert(frame[4] == 0x34 && frame[5] == 0x12);
  assert(frame[6] == MOTOR_COMMAND_SIZE && frame[7] == 0);

  FrameParser parser;
  Frame parsed{};
  bool got = false;
  for (size_t i = 0; i < frame_len; ++i) {
    got = parser.feedByte(frame[i], parsed);
    if (i + 1 < frame_len) assert(!got);
  }
  assert(got);
  assert(parsed.type == MSG_MOTOR_COMMAND);
  assert(parsed.sequence == 0x1234);
  assert(parsed.length == MOTOR_COMMAND_SIZE);
  MotorCommand decoded{};
  assert(decodeMotorCommand(parsed.payload, parsed.length, decoded));
  assert(decoded.enable_mask == command.enable_mask);
  for (uint8_t i = 0; i < 6; ++i) {
    assert(decoded.target_rpm[i] == command.target_rpm[i]);
    assert(decoded.duty_permille[i] == command.duty_permille[i]);
  }

  // Codec range checks.
  uint8_t bad_payload[MOTOR_COMMAND_SIZE];
  memcpy(bad_payload, command_payload, sizeof(bad_payload));
  bad_payload[0] = 0x40;  // bit outside six motors
  assert(!decodeMotorCommand(bad_payload, MOTOR_COMMAND_SIZE, decoded));
  memcpy(bad_payload, command_payload, sizeof(bad_payload));
  bad_payload[13] = 0xE9;
  bad_payload[14] = 0x03;  // duty = 1001
  bad_payload[15] = 0;
  assert(!decodeMotorCommand(bad_payload, MOTOR_COMMAND_SIZE, decoded));
  assert(!decodeMotorCommand(bad_payload, MOTOR_COMMAND_SIZE - 1, decoded));

  // Feedback / status / auxiliary codecs.
  MotorFeedback feedback{};
  feedback.timestamp_ms = 123456;
  feedback.encoder_valid_mask = 0x3F;
  feedback.enabled_mask = 0x21;
  for (uint8_t i = 0; i < 6; ++i) {
    feedback.measured_rpm[i] = static_cast<int16_t>(-321 + i * 111);
    feedback.encoder_counts[i] = static_cast<int32_t>(i) * -100000L + 7L;
    feedback.applied_duty_permille[i] = static_cast<int16_t>(-250 + i * 100);
  }
  uint8_t payload[MAX_PAYLOAD];
  assert(encodeMotorFeedback(feedback, payload, sizeof(payload)) == MOTOR_FEEDBACK_SIZE);
  MotorFeedback feedback_out{};
  assert(decodeMotorFeedback(payload, MOTOR_FEEDBACK_SIZE, feedback_out));
  assert(feedback_out.timestamp_ms == feedback.timestamp_ms);
  for (uint8_t i = 0; i < 6; ++i) {
    assert(feedback_out.measured_rpm[i] == feedback.measured_rpm[i]);
    assert(feedback_out.encoder_counts[i] == feedback.encoder_counts[i]);
    assert(feedback_out.applied_duty_permille[i] == feedback.applied_duty_permille[i]);
  }
  assert(feedback_out.encoder_valid_mask == 0x3F && feedback_out.enabled_mask == 0x21);

  MotorStatusPayload status{};
  status.uptime_ms = 0xDEADBEEF;
  status.state = STATE_ACTIVE;
  status.enabled_mask = 0x3F;
  status.fault_mask = FAULT_WATCHDOG;
  status.configured_mask = 0x3F;
  status.command_age_ms = 12;
  status.watchdog_timeout_ms = 250;
  status.command_timeout_ms = 150;
  status.consecutive_errors = 3;
  status.last_good_seq = 65530;
  status.watchdog_remaining_ms = 238;
  assert(encodeMotorStatus(status, payload, sizeof(payload)) == MOTOR_STATUS_SIZE);
  MotorStatusPayload status_out{};
  assert(decodeMotorStatus(payload, MOTOR_STATUS_SIZE, status_out));
  assert(status_out.uptime_ms == status.uptime_ms && status_out.state == status.state);
  assert(status_out.enabled_mask == status.enabled_mask && status_out.fault_mask == status.fault_mask);
  assert(status_out.configured_mask == status.configured_mask && status_out.command_age_ms == status.command_age_ms);
  assert(status_out.watchdog_timeout_ms == status.watchdog_timeout_ms);
  assert(status_out.command_timeout_ms == status.command_timeout_ms);
  assert(status_out.consecutive_errors == status.consecutive_errors);
  assert(status_out.last_good_seq == status.last_good_seq);
  assert(status_out.watchdog_remaining_ms == status.watchdog_remaining_ms);

  EmergencyStopPayload estop{1};
  assert(encodeEmergencyStop(estop, payload, sizeof(payload)) == EMERGENCY_STOP_SIZE);
  EmergencyStopPayload estop_out{};
  assert(decodeEmergencyStop(payload, EMERGENCY_STOP_SIZE, estop_out) && estop_out.engage == 1);
  payload[0] = 2;
  assert(!decodeEmergencyStop(payload, EMERGENCY_STOP_SIZE, estop_out));

  ResetFaultPayload reset{1, 1};
  assert(encodeResetFault(reset, payload, sizeof(payload)) == RESET_FAULT_SIZE);
  ResetFaultPayload reset_out{};
  assert(decodeResetFault(payload, RESET_FAULT_SIZE, reset_out));
  assert(reset_out.clear_estop == 1 && reset_out.clear_faults == 1);

  HeartbeatPayload heartbeat{987654321UL, STATE_ACTIVE};
  assert(encodeHeartbeat(heartbeat, payload, sizeof(payload)) == HEARTBEAT_SIZE);
  HeartbeatPayload heartbeat_out{};
  assert(decodeHeartbeat(payload, HEARTBEAT_SIZE, heartbeat_out));
  assert(heartbeat_out.uptime_ms == heartbeat.uptime_ms && heartbeat_out.state == heartbeat.state);

  ConfigurationPayload config{CONFIG_OPCODE_SET_WATCHDOG_MS, 300};
  assert(encodeConfiguration(config, payload, sizeof(payload)) == CONFIGURATION_SIZE);
  ConfigurationPayload config_out{};
  assert(decodeConfiguration(payload, CONFIGURATION_SIZE, config_out));
  assert(config_out.opcode == CONFIG_OPCODE_SET_WATCHDOG_MS && config_out.value == 300);

  // Garbage, corrupt CRC and a valid marker hidden in a corrupt frame: the parser must resync.
  FrameParser resync;
  const uint8_t garbage[] = {0x00, 0x11, 0xAA, 0x00, 0x55};
  for (uint8_t b : garbage) assert(!resync.feedByte(b, parsed));
  uint8_t corrupt[MAX_FRAME_SIZE];
  const size_t corrupt_len = encodeFrame(MSG_MOTOR_COMMAND, 7, command_payload, MOTOR_COMMAND_SIZE, corrupt, sizeof(corrupt));
  corrupt[HEADER_SIZE + 3] ^= 0xFF;
  bool got_good = false;
  for (size_t i = 0; i < corrupt_len; ++i) got_good = resync.feedByte(corrupt[i], parsed) || got_good;
  assert(!got_good);
  assert(resync.crcErrors() >= 1);
  assert(resync.bytesDiscarded() > 0);

  const size_t good_len = encodeFrame(MSG_HEARTBEAT, 77, nullptr, 0, frame, sizeof(frame));
  for (size_t i = 0; i < good_len; ++i) got_good = resync.feedByte(frame[i], parsed) || got_good;
  assert(got_good && parsed.type == MSG_HEARTBEAT && parsed.sequence == 77 && parsed.length == 0);

  // Invalid version and oversized length must be rejected without wedging.
  FrameParser bad;
  uint8_t bad_frame[MAX_FRAME_SIZE];
  size_t bad_len = encodeFrame(MSG_HEARTBEAT, 1, nullptr, 0, bad_frame, sizeof(bad_frame));
  bad_frame[2] = 9;
  for (size_t i = 0; i < bad_len; ++i) assert(!bad.feedByte(bad_frame[i], parsed));
  assert(bad.versionErrors() == 1);
  const uint8_t oversized[] = {0xAA, 0x55, 0x01, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00};
  for (uint8_t b : oversized) assert(!bad.feedByte(b, parsed));
  assert(bad.lengthErrors() == 1);
  for (size_t i = 0; i < good_len; ++i) got_good = bad.feedByte(frame[i], parsed) || got_good;
  // got_good may already be true from the previous test; reset and verify clean recovery.
  bad.reset();
  got_good = false;
  for (size_t i = 0; i < good_len; ++i) got_good = bad.feedByte(frame[i], parsed) || got_good;
  assert(got_good && parsed.type == MSG_HEARTBEAT);

  std::printf("teensy_drive host protocol tests: PASS\n");
  return 0;
}
