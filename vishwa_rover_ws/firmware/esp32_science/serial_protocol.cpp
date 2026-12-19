#include "serial_protocol.h"

#include <string.h>

namespace vishwa {
namespace {

void writeU16(uint8_t *p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}
uint16_t readU16(const uint8_t *p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
void writeU32(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}
uint32_t readU32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
uint32_t floatBits(float value) {
  uint32_t bits = 0;
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}
float bitsFloat(uint32_t bits) {
  float value = 0.0f;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

}  // namespace

uint16_t crc16CcittFalse(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

size_t encodeFrame(uint8_t type, uint16_t sequence, const uint8_t *payload, uint8_t payload_length,
                   uint8_t *out, size_t capacity) {
  if (payload_length > MAX_PAYLOAD || capacity < static_cast<size_t>(HEADER_SIZE + payload_length + CRC_SIZE)) {
    return 0;
  }
  out[0] = SOF1;
  out[1] = SOF2;
  out[2] = PROTOCOL_VERSION;
  out[3] = type;
  writeU16(out + 4, sequence);
  writeU16(out + 6, payload_length);
  if (payload_length > 0 && payload != nullptr) {
    memcpy(out + HEADER_SIZE, payload, payload_length);
  }
  const uint16_t crc = crc16CcittFalse(out + 2, static_cast<size_t>(HEADER_SIZE - 2) + payload_length);
  writeU16(out + HEADER_SIZE + payload_length, crc);
  return static_cast<size_t>(HEADER_SIZE + payload_length + CRC_SIZE);
}

void FrameParser::reset() {
  length_ = 0;
  frames_ok_ = 0;
  crc_errors_ = 0;
  version_errors_ = 0;
  length_errors_ = 0;
  framing_errors_ = 0;
  bytes_discarded_ = 0;
}

bool FrameParser::feedByte(uint8_t byte, Frame &out) {
  if (length_ >= sizeof(buffer_)) {
    length_ = 0;
    framing_errors_++;
  }
  buffer_[length_++] = byte;
  return processBuffer(out);
}

bool FrameParser::processBuffer(Frame &out) {
  while (true) {
    uint8_t start = 0;
    bool found = false;
    for (uint8_t i = 0; i + 1 < length_; ++i) {
      if (buffer_[i] == SOF1 && buffer_[i + 1] == SOF2) {
        start = i;
        found = true;
        break;
      }
    }
    if (!found) {
      if (length_ > 0 && buffer_[length_ - 1] == SOF1) {
        if (length_ > 1) bytes_discarded_ += static_cast<uint32_t>(length_ - 1);
        buffer_[0] = SOF1;
        length_ = 1;
      } else {
        bytes_discarded_ += length_;
        length_ = 0;
      }
      return false;
    }
    if (start > 0) {
      bytes_discarded_ += start;
      memmove(buffer_, buffer_ + start, static_cast<size_t>(length_ - start));
      length_ = static_cast<uint8_t>(length_ - start);
    }
    if (length_ < HEADER_SIZE) return false;
    const uint8_t version = buffer_[2];
    const uint8_t type = buffer_[3];
    const uint16_t sequence = readU16(buffer_ + 4);
    const uint16_t payload_length = readU16(buffer_ + 6);
    if (version != PROTOCOL_VERSION) {
      version_errors_++;
      framing_errors_++;
      memmove(buffer_, buffer_ + 1, static_cast<size_t>(--length_));
      continue;
    }
    if (payload_length > MAX_PAYLOAD) {
      length_errors_++;
      framing_errors_++;
      memmove(buffer_, buffer_ + 1, static_cast<size_t>(--length_));
      continue;
    }
    const uint8_t total = static_cast<uint8_t>(HEADER_SIZE + payload_length + CRC_SIZE);
    if (length_ < total) return false;
    const uint16_t received_crc = readU16(buffer_ + HEADER_SIZE + payload_length);
    const uint16_t calculated_crc = crc16CcittFalse(buffer_ + 2, static_cast<size_t>(HEADER_SIZE - 2) + payload_length);
    if (received_crc != calculated_crc) {
      crc_errors_++;
      framing_errors_++;
      memmove(buffer_, buffer_ + 1, static_cast<size_t>(--length_));
      continue;
    }
    out.version = version;
    out.type = type;
    out.sequence = sequence;
    out.length = static_cast<uint8_t>(payload_length);
    if (payload_length > 0) memcpy(out.payload, buffer_ + HEADER_SIZE, payload_length);
    frames_ok_++;
    const uint8_t remaining = static_cast<uint8_t>(length_ - total);
    if (remaining > 0) memmove(buffer_, buffer_ + total, remaining);
    length_ = remaining;
    return true;
  }
}

size_t encodeServoCommand(const ServoCommandPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < SERVO_COMMAND_SIZE) return 0;
  out[0] = payload.servo_id;
  out[1] = payload.command;
  writeU16(out + 2, static_cast<uint16_t>(payload.angle_cdeg));
  return SERVO_COMMAND_SIZE;
}
bool decodeServoCommand(const uint8_t *payload, uint8_t length, ServoCommandPayload &out) {
  if (payload == nullptr || length != SERVO_COMMAND_SIZE) return false;
  if (payload[0] > SERVO_COUNT) return false;                 // 0 = all, 1..3
  if (payload[1] > SERVO_CMD_SAFE) return false;              // 0..6
  const int16_t angle = static_cast<int16_t>(readU16(payload + 2));
  if (payload[1] == SERVO_CMD_DIRECT_ANGLE && (angle < 0 || angle > 18000)) return false;
  out.servo_id = payload[0];
  out.command = payload[1];
  out.angle_cdeg = angle;
  return true;
}
size_t encodeServoStatus(const ServoStatusPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < SERVO_STATUS_SIZE) return 0;
  writeU32(out, payload.timestamp_ms);
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    writeU32(out + 4 + i * 4, floatBits(payload.position_deg[i]));
    writeU32(out + 16 + i * 4, floatBits(payload.target_deg[i]));
    out[28 + i] = payload.state[i];
  }
  out[31] = payload.attached_mask;
  out[32] = payload.fault_mask;
  return SERVO_STATUS_SIZE;
}
bool decodeServoStatus(const uint8_t *payload, uint8_t length, ServoStatusPayload &out) {
  if (payload == nullptr || length != SERVO_STATUS_SIZE) return false;
  out.timestamp_ms = readU32(payload);
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    out.position_deg[i] = bitsFloat(readU32(payload + 4 + i * 4));
    out.target_deg[i] = bitsFloat(readU32(payload + 16 + i * 4));
    out.state[i] = payload[28 + i];
  }
  out.attached_mask = payload[31];
  out.fault_mask = payload[32];
  return true;
}
size_t encodePumpCommand(const PumpCommandPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < PUMP_COMMAND_SIZE) return 0;
  out[0] = payload.pump_id;
  out[1] = payload.action;
  return PUMP_COMMAND_SIZE;
}
bool decodePumpCommand(const uint8_t *payload, uint8_t length, PumpCommandPayload &out) {
  if (payload == nullptr || length != PUMP_COMMAND_SIZE) return false;
  if (payload[0] > PUMP_COUNT) return false;   // 0 = all, 1..5
  if (payload[1] > PUMP_ACTION_ALL_OFF) return false;
  if (payload[1] != PUMP_ACTION_ALL_OFF && payload[0] == 0) return false;
  out.pump_id = payload[0];
  out.action = payload[1];
  return true;
}
size_t encodePumpStatus(const PumpStatusPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < PUMP_STATUS_SIZE) return 0;
  writeU32(out, payload.timestamp_ms);
  out[4] = payload.on_mask;
  out[5] = payload.relay_mask;
  out[6] = payload.fault_mask;
  out[7] = payload.configured_mask;
  out[8] = payload.state;
  out[9] = payload.estop_latched;
  out[10] = payload.watchdog_latched;
  return PUMP_STATUS_SIZE;
}
bool decodePumpStatus(const uint8_t *payload, uint8_t length, PumpStatusPayload &out) {
  if (payload == nullptr || length != PUMP_STATUS_SIZE) return false;
  out.timestamp_ms = readU32(payload);
  out.on_mask = payload[4];
  out.relay_mask = payload[5];
  out.fault_mask = payload[6];
  out.configured_mask = payload[7];
  out.state = payload[8];
  out.estop_latched = payload[9];
  out.watchdog_latched = payload[10];
  return true;
}
size_t encodeEmergencyStop(const EmergencyStopPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < EMERGENCY_STOP_SIZE) return 0;
  out[0] = payload.engage;
  return EMERGENCY_STOP_SIZE;
}
bool decodeEmergencyStop(const uint8_t *payload, uint8_t length, EmergencyStopPayload &out) {
  if (payload == nullptr || length != EMERGENCY_STOP_SIZE || payload[0] > 1) return false;
  out.engage = payload[0];
  return true;
}
size_t encodeResetFault(const ResetFaultPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < RESET_FAULT_SIZE) return 0;
  out[0] = payload.clear_estop;
  out[1] = payload.clear_faults;
  return RESET_FAULT_SIZE;
}
bool decodeResetFault(const uint8_t *payload, uint8_t length, ResetFaultPayload &out) {
  if (payload == nullptr || length != RESET_FAULT_SIZE || payload[0] > 1 || payload[1] > 1) return false;
  out.clear_estop = payload[0];
  out.clear_faults = payload[1];
  return true;
}
size_t encodeHeartbeat(const HeartbeatPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < HEARTBEAT_SIZE) return 0;
  writeU32(out, payload.uptime_ms);
  out[4] = payload.state;
  out[5] = 0;
  out[6] = 0;
  out[7] = 0;
  return HEARTBEAT_SIZE;
}
bool decodeHeartbeat(const uint8_t *payload, uint8_t length, HeartbeatPayload &out) {
  if (payload == nullptr || length != HEARTBEAT_SIZE) return false;
  out.uptime_ms = readU32(payload);
  out.state = payload[4];
  return true;
}

}  // namespace vishwa
