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
int16_t readI16(const uint8_t *p) { return static_cast<int16_t>(readU16(p)); }
void writeI16(uint8_t *p, int16_t v) { writeU16(p, static_cast<uint16_t>(v)); }
int32_t readI32(const uint8_t *p) { return static_cast<int32_t>(readU32(p)); }
void writeI32(uint8_t *p, int32_t v) { writeU32(p, static_cast<uint32_t>(v)); }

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
    // Should be unreachable because processBuffer() runs on every byte, but
    // never allow a buffer overrun.
    length_ = 0;
    framing_errors_++;
  }
  buffer_[length_++] = byte;
  return processBuffer(out);
}

bool FrameParser::processBuffer(Frame &out) {
  while (true) {
    // Find start marker.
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
      // Keep a trailing SOF1: it may be the first half of a split marker.
      if (length_ > 0 && buffer_[length_ - 1] == SOF1) {
        if (length_ > 1) {
          bytes_discarded_ += static_cast<uint32_t>(length_ - 1);
        }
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
    if (length_ < HEADER_SIZE) {
      return false;
    }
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
    if (length_ < total) {
      return false;
    }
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
    if (payload_length > 0) {
      memcpy(out.payload, buffer_ + HEADER_SIZE, payload_length);
    }
    frames_ok_++;
    const uint8_t remaining = static_cast<uint8_t>(length_ - total);
    if (remaining > 0) {
      memmove(buffer_, buffer_ + total, remaining);
    }
    length_ = remaining;
    return true;
  }
}

size_t encodeMotorCommand(const MotorCommand &command, uint8_t *out, size_t capacity) {
  if (capacity < MOTOR_COMMAND_SIZE) return 0;
  out[0] = command.enable_mask;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    writeI16(out + 1 + i * 2, command.target_rpm[i]);
    writeI16(out + 13 + i * 2, command.duty_permille[i]);
  }
  return MOTOR_COMMAND_SIZE;
}

bool decodeMotorCommand(const uint8_t *payload, uint8_t length, MotorCommand &out) {
  if (payload == nullptr || length != MOTOR_COMMAND_SIZE) return false;
  if ((payload[0] & ~ALL_MOTORS_MASK) != 0) return false;
  MotorCommand decoded{};
  decoded.enable_mask = payload[0];
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    decoded.target_rpm[i] = readI16(payload + 1 + i * 2);
    decoded.duty_permille[i] = readI16(payload + 13 + i * 2);
    if (decoded.duty_permille[i] < -1000 || decoded.duty_permille[i] > 1000) return false;
  }
  out = decoded;
  return true;
}

size_t encodeMotorFeedback(const MotorFeedback &feedback, uint8_t *out, size_t capacity) {
  if (capacity < MOTOR_FEEDBACK_SIZE) return 0;
  writeU32(out, feedback.timestamp_ms);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    writeI16(out + 4 + i * 2, feedback.measured_rpm[i]);
    writeI32(out + 16 + i * 4, feedback.encoder_counts[i]);
    writeI16(out + 40 + i * 2, feedback.applied_duty_permille[i]);
  }
  out[52] = feedback.encoder_valid_mask;
  out[53] = feedback.enabled_mask;
  return MOTOR_FEEDBACK_SIZE;
}

bool decodeMotorFeedback(const uint8_t *payload, uint8_t length, MotorFeedback &out) {
  if (payload == nullptr || length != MOTOR_FEEDBACK_SIZE) return false;
  MotorFeedback decoded{};
  decoded.timestamp_ms = readU32(payload);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    decoded.measured_rpm[i] = readI16(payload + 4 + i * 2);
    decoded.encoder_counts[i] = readI32(payload + 16 + i * 4);
    decoded.applied_duty_permille[i] = readI16(payload + 40 + i * 2);
  }
  decoded.encoder_valid_mask = payload[52];
  decoded.enabled_mask = payload[53];
  out = decoded;
  return true;
}

size_t encodeMotorStatus(const MotorStatusPayload &status, uint8_t *out, size_t capacity) {
  if (capacity < MOTOR_STATUS_SIZE) return 0;
  writeU32(out + 0, status.uptime_ms);
  out[4] = status.state;
  out[5] = status.enabled_mask;
  out[6] = status.fault_mask;
  out[7] = status.configured_mask;
  writeU16(out + 8, status.command_age_ms);
  writeU16(out + 10, status.watchdog_timeout_ms);
  writeU16(out + 12, status.command_timeout_ms);
  writeU16(out + 14, status.consecutive_errors);
  writeU16(out + 16, status.last_good_seq);
  writeU16(out + 18, status.watchdog_remaining_ms);
  return MOTOR_STATUS_SIZE;
}

bool decodeMotorStatus(const uint8_t *payload, uint8_t length, MotorStatusPayload &out) {
  if (payload == nullptr || length != MOTOR_STATUS_SIZE) return false;
  out.uptime_ms = readU32(payload + 0);
  out.state = payload[4];
  out.enabled_mask = payload[5];
  out.fault_mask = payload[6];
  out.configured_mask = payload[7];
  out.command_age_ms = readU16(payload + 8);
  out.watchdog_timeout_ms = readU16(payload + 10);
  out.command_timeout_ms = readU16(payload + 12);
  out.consecutive_errors = readU16(payload + 14);
  out.last_good_seq = readU16(payload + 16);
  out.watchdog_remaining_ms = readU16(payload + 18);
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

size_t encodeConfiguration(const ConfigurationPayload &payload, uint8_t *out, size_t capacity) {
  if (capacity < CONFIGURATION_SIZE) return 0;
  out[0] = payload.opcode;
  writeU16(out + 1, payload.value);
  return CONFIGURATION_SIZE;
}
bool decodeConfiguration(const uint8_t *payload, uint8_t length, ConfigurationPayload &out) {
  if (payload == nullptr || length != CONFIGURATION_SIZE) return false;
  out.opcode = payload[0];
  out.value = readU16(payload + 1);
  return true;
}

}  // namespace vishwa
