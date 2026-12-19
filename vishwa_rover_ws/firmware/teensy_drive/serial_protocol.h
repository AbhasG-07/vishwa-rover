// VISHWA Teensy 4.1 serial protocol and framing.
// This file is platform independent (no Arduino headers) so it can be tested
// on a host with g++. The Python bridge uses the identical wire format from
// vishwa_common/protocol.py.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace vishwa {

constexpr uint8_t PROTOCOL_VERSION = 1;
constexpr uint8_t SOF1 = 0xAA;
constexpr uint8_t SOF2 = 0x55;
constexpr uint8_t MAX_PAYLOAD = 64;
constexpr uint8_t HEADER_SIZE = 8;   // SOF1 SOF2 VER TYPE SEQ(2) LEN(2)
constexpr uint8_t CRC_SIZE = 2;
constexpr uint8_t MAX_FRAME_SIZE = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE;
constexpr uint8_t MOTOR_COUNT = 6;
constexpr uint8_t ALL_MOTORS_MASK = 0x3F;

// Message types. Values are part of the wire contract.
enum MessageType : uint8_t {
  MSG_MOTOR_COMMAND = 1,
  MSG_MOTOR_FEEDBACK = 2,
  MSG_MOTOR_STATUS = 3,
  MSG_EMERGENCY_STOP = 4,
  MSG_RESET_FAULT = 5,
  MSG_HEARTBEAT = 6,
  MSG_CONFIGURATION = 7,
};

// Controller states are mirrored in MotorStatus.msg.
enum ControllerState : uint8_t {
  STATE_BOOT_SAFE = 0,
  STATE_ACTIVE = 1,
  STATE_WATCHDOG_LATCHED = 2,
  STATE_ESTOP_LATCHED = 3,
  STATE_DRIVER_FAULT = 4,
};

// Fault bits are mirrored in MotorStatus.msg.
constexpr uint8_t FAULT_DRIVER_UNCONFIGURED = 1u << 0;
constexpr uint8_t FAULT_DRIVER_FAULT = 1u << 1;
constexpr uint8_t FAULT_WATCHDOG = 1u << 2;
constexpr uint8_t FAULT_ESTOP = 1u << 3;
constexpr uint8_t FAULT_SERIAL = 1u << 4;
constexpr uint8_t FAULT_INVALID_COMMAND = 1u << 5;

// Configuration opcodes.
constexpr uint8_t CONFIG_OPCODE_GET_INFO = 1;
constexpr uint8_t CONFIG_OPCODE_SET_WATCHDOG_MS = 2;

constexpr uint8_t MOTOR_COMMAND_SIZE = 25;  // mask + 6*i16 rpm + 6*i16 duty
constexpr uint8_t MOTOR_FEEDBACK_SIZE = 54; // ts + 6*i16 rpm + 6*i32 counts + 6*i16 duty + 2 masks
constexpr uint8_t MOTOR_STATUS_SIZE = 20;
constexpr uint8_t EMERGENCY_STOP_SIZE = 1;
constexpr uint8_t RESET_FAULT_SIZE = 2;
constexpr uint8_t HEARTBEAT_SIZE = 8;
constexpr uint8_t CONFIGURATION_SIZE = 3;

struct Frame {
  uint8_t version;
  uint8_t type;
  uint16_t sequence;
  uint8_t length;
  uint8_t payload[MAX_PAYLOAD];
};

struct MotorCommand {
  uint8_t enable_mask;
  int16_t target_rpm[MOTOR_COUNT];
  int16_t duty_permille[MOTOR_COUNT];
};

struct MotorFeedback {
  uint32_t timestamp_ms;
  int16_t measured_rpm[MOTOR_COUNT];
  int32_t encoder_counts[MOTOR_COUNT];
  int16_t applied_duty_permille[MOTOR_COUNT];
  uint8_t encoder_valid_mask;
  uint8_t enabled_mask;
};

struct MotorStatusPayload {
  uint32_t uptime_ms;
  uint8_t state;
  uint8_t enabled_mask;
  uint8_t fault_mask;
  uint8_t configured_mask;
  uint16_t command_age_ms;
  uint16_t watchdog_timeout_ms;
  uint16_t command_timeout_ms;
  uint16_t consecutive_errors;
  uint16_t last_good_seq;
  uint16_t watchdog_remaining_ms;
};

struct EmergencyStopPayload {
  uint8_t engage;
};

struct ResetFaultPayload {
  uint8_t clear_estop;
  uint8_t clear_faults;
};

struct HeartbeatPayload {
  uint32_t uptime_ms;
  uint8_t state;
};

struct ConfigurationPayload {
  uint8_t opcode;
  uint16_t value;
};

uint16_t crc16CcittFalse(const uint8_t *data, size_t length);

// Encodes a complete frame into out[0..capacity). Returns frame size or 0.
size_t encodeFrame(uint8_t type, uint16_t sequence, const uint8_t *payload, uint8_t payload_length,
                   uint8_t *out, size_t capacity);

// Incremental, non-blocking byte parser with resynchronisation and counters.
class FrameParser {
 public:
  void reset();
  // Returns true when one complete, valid frame was produced in out.
  // Call repeatedly for each received byte; invalid frames increment counters.
  bool feedByte(uint8_t byte, Frame &out);

  uint32_t framesOk() const { return frames_ok_; }
  uint32_t crcErrors() const { return crc_errors_; }
  uint32_t versionErrors() const { return version_errors_; }
  uint32_t lengthErrors() const { return length_errors_; }
  uint32_t framingErrors() const { return framing_errors_; }
  uint32_t bytesDiscarded() const { return bytes_discarded_; }

 private:
  bool processBuffer(Frame &out);
  uint8_t buffer_[MAX_FRAME_SIZE + 4] = {0};
  uint8_t length_ = 0;
  uint32_t frames_ok_ = 0;
  uint32_t crc_errors_ = 0;
  uint32_t version_errors_ = 0;
  uint32_t length_errors_ = 0;
  uint32_t framing_errors_ = 0;
  uint32_t bytes_discarded_ = 0;
};

// Payload codecs. Decoders return false for wrong length or out-of-range fields.
size_t encodeMotorCommand(const MotorCommand &command, uint8_t *out, size_t capacity);
bool decodeMotorCommand(const uint8_t *payload, uint8_t length, MotorCommand &out);

size_t encodeMotorFeedback(const MotorFeedback &feedback, uint8_t *out, size_t capacity);
bool decodeMotorFeedback(const uint8_t *payload, uint8_t length, MotorFeedback &out);

size_t encodeMotorStatus(const MotorStatusPayload &status, uint8_t *out, size_t capacity);
bool decodeMotorStatus(const uint8_t *payload, uint8_t length, MotorStatusPayload &out);

size_t encodeEmergencyStop(const EmergencyStopPayload &payload, uint8_t *out, size_t capacity);
bool decodeEmergencyStop(const uint8_t *payload, uint8_t length, EmergencyStopPayload &out);
size_t encodeResetFault(const ResetFaultPayload &payload, uint8_t *out, size_t capacity);
bool decodeResetFault(const uint8_t *payload, uint8_t length, ResetFaultPayload &out);
size_t encodeHeartbeat(const HeartbeatPayload &payload, uint8_t *out, size_t capacity);
bool decodeHeartbeat(const uint8_t *payload, uint8_t length, HeartbeatPayload &out);
size_t encodeConfiguration(const ConfigurationPayload &payload, uint8_t *out, size_t capacity);
bool decodeConfiguration(const uint8_t *payload, uint8_t length, ConfigurationPayload &out);

}  // namespace vishwa
