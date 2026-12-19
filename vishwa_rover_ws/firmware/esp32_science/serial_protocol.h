// VISHWA ESP32 science-module serial protocol and framing.
// Platform independent (no Arduino headers) so the exact wire format can be
// compiled and tested on a host. Framing is identical to the Teensy link.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace vishwa {

constexpr uint8_t PROTOCOL_VERSION = 1;
constexpr uint8_t SOF1 = 0xAA;
constexpr uint8_t SOF2 = 0x55;
constexpr uint8_t MAX_PAYLOAD = 64;
constexpr uint8_t HEADER_SIZE = 8;
constexpr uint8_t CRC_SIZE = 2;
constexpr uint8_t MAX_FRAME_SIZE = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE;
constexpr uint8_t SERVO_COUNT = 3;
constexpr uint8_t PUMP_COUNT = 5;

enum MessageType : uint8_t {
  MSG_SERVO_COMMAND = 1,
  MSG_SERVO_STATUS = 2,
  MSG_PUMP_COMMAND = 3,
  MSG_PUMP_STATUS = 4,
  MSG_EMERGENCY_STOP = 5,
  MSG_RESET_FAULT = 6,
  MSG_HEARTBEAT = 7,
};

enum Esp32State : uint8_t {
  STATE_BOOT_SAFE = 0,
  STATE_ACTIVE = 1,
  STATE_ESTOP_LATCHED = 2,
  STATE_WATCHDOG_LATCHED = 3,
};

enum ServoCommandCode : uint8_t {
  SERVO_CMD_DIRECT_ANGLE = 0,
  SERVO_CMD_PRESET_1 = 1,
  SERVO_CMD_PRESET_2 = 2,
  SERVO_CMD_PRESET_3 = 3,
  SERVO_CMD_HOLD = 4,
  SERVO_CMD_DETACH = 5,
  SERVO_CMD_SAFE = 6,
};

enum PumpAction : uint8_t {
  PUMP_ACTION_OFF = 0,
  PUMP_ACTION_ON = 1,
  PUMP_ACTION_ALL_OFF = 2,
};

enum ServoState : uint8_t {
  SERVO_STATE_UNKNOWN = 0,
  SERVO_STATE_AT_TARGET = 1,
  SERVO_STATE_MOVING = 2,
  SERVO_STATE_DETACHED = 3,
  SERVO_STATE_UNCONFIGURED = 4,
};

constexpr uint8_t SERVO_FAULT_UNCONFIGURED = 1u << 0;
constexpr uint8_t PUMP_FAULT_UNCONFIGURED = 1u << 0;

constexpr uint8_t SERVO_COMMAND_SIZE = 4;   // servo_id u8, command u8, angle_cdeg i16
constexpr uint8_t SERVO_STATUS_SIZE = 33;   // ts u32, pos 3*f32, target 3*f32, state[3], attached, fault
constexpr uint8_t PUMP_COMMAND_SIZE = 2;    // pump_id u8, action u8
constexpr uint8_t PUMP_STATUS_SIZE = 11;    // ts u32 + 7 masks/flags
constexpr uint8_t EMERGENCY_STOP_SIZE = 1;
constexpr uint8_t RESET_FAULT_SIZE = 2;
constexpr uint8_t HEARTBEAT_SIZE = 8;

struct Frame {
  uint8_t version;
  uint8_t type;
  uint16_t sequence;
  uint8_t length;
  uint8_t payload[MAX_PAYLOAD];
};

struct ServoCommandPayload {
  uint8_t servo_id;       // 0 = all, 1..3 = channel
  uint8_t command;        // ServoCommandCode
  int16_t angle_cdeg;     // 0.01 degree units for direct angle commands
};

struct ServoStatusPayload {
  uint32_t timestamp_ms;
  float position_deg[SERVO_COUNT];
  float target_deg[SERVO_COUNT];
  uint8_t state[SERVO_COUNT];
  uint8_t attached_mask;
  uint8_t fault_mask;
};

struct PumpCommandPayload {
  uint8_t pump_id;  // 0 = all/ignored for ALL_OFF, 1..5 = channel
  uint8_t action;   // PumpAction
};

struct PumpStatusPayload {
  uint32_t timestamp_ms;
  uint8_t on_mask;
  uint8_t relay_mask;
  uint8_t fault_mask;
  uint8_t configured_mask;
  uint8_t state;
  uint8_t estop_latched;
  uint8_t watchdog_latched;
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

uint16_t crc16CcittFalse(const uint8_t *data, size_t length);
size_t encodeFrame(uint8_t type, uint16_t sequence, const uint8_t *payload, uint8_t payload_length,
                   uint8_t *out, size_t capacity);

class FrameParser {
 public:
  void reset();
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

size_t encodeServoCommand(const ServoCommandPayload &payload, uint8_t *out, size_t capacity);
bool decodeServoCommand(const uint8_t *payload, uint8_t length, ServoCommandPayload &out);
size_t encodeServoStatus(const ServoStatusPayload &payload, uint8_t *out, size_t capacity);
bool decodeServoStatus(const uint8_t *payload, uint8_t length, ServoStatusPayload &out);
size_t encodePumpCommand(const PumpCommandPayload &payload, uint8_t *out, size_t capacity);
bool decodePumpCommand(const uint8_t *payload, uint8_t length, PumpCommandPayload &out);
size_t encodePumpStatus(const PumpStatusPayload &payload, uint8_t *out, size_t capacity);
bool decodePumpStatus(const uint8_t *payload, uint8_t length, PumpStatusPayload &out);
size_t encodeEmergencyStop(const EmergencyStopPayload &payload, uint8_t *out, size_t capacity);
bool decodeEmergencyStop(const uint8_t *payload, uint8_t length, EmergencyStopPayload &out);
size_t encodeResetFault(const ResetFaultPayload &payload, uint8_t *out, size_t capacity);
bool decodeResetFault(const uint8_t *payload, uint8_t length, ResetFaultPayload &out);
size_t encodeHeartbeat(const HeartbeatPayload &payload, uint8_t *out, size_t capacity);
bool decodeHeartbeat(const uint8_t *payload, uint8_t length, HeartbeatPayload &out);

}  // namespace vishwa
