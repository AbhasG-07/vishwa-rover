"""Payload codecs for the Teensy 4.1 drive-controller serial protocol."""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from vishwa_common.protocol import MAX_PAYLOAD, encode_frame  # noqa: F401

MOTOR_COUNT = 6

MSG_MOTOR_COMMAND = 1
MSG_MOTOR_FEEDBACK = 2
MSG_MOTOR_STATUS = 3
MSG_EMERGENCY_STOP = 4
MSG_RESET_FAULT = 5
MSG_HEARTBEAT = 6
MSG_CONFIGURATION = 7

STATE_BOOT_SAFE = 0
STATE_ACTIVE = 1
STATE_WATCHDOG_LATCHED = 2
STATE_ESTOP_LATCHED = 3
STATE_DRIVER_FAULT = 4
STATE_OFFLINE = 254
STATE_CONNECTING = 255

STATE_NAMES: Dict[int, str] = {
    STATE_BOOT_SAFE: "BOOT_SAFE",
    STATE_ACTIVE: "ACTIVE",
    STATE_WATCHDOG_LATCHED: "WATCHDOG_LATCHED",
    STATE_ESTOP_LATCHED: "ESTOP_LATCHED",
    STATE_DRIVER_FAULT: "DRIVER_FAULT",
    STATE_OFFLINE: "OFFLINE",
    STATE_CONNECTING: "CONNECTING",
}

STATE_FAULT_STATES = {STATE_WATCHDOG_LATCHED, STATE_ESTOP_LATCHED, STATE_DRIVER_FAULT}

FAULT_DRIVER_UNCONFIGURED = 1 << 0
FAULT_DRIVER_FAULT = 1 << 1
FAULT_WATCHDOG = 1 << 2
FAULT_ESTOP = 1 << 3
FAULT_SERIAL = 1 << 4
FAULT_INVALID_COMMAND = 1 << 5

CONFIG_OPCODE_GET_INFO = 1
CONFIG_OPCODE_SET_WATCHDOG_MS = 2

_CMD = struct.Struct("<B6h6h")
_FEEDBACK = struct.Struct("<I6h6i6hBB")
_STATUS = struct.Struct("<IBBBBHHHHHH")
_ESTOP = struct.Struct("<B")
_RESET = struct.Struct("<BB")
_HEARTBEAT = struct.Struct("<IB3x")
_CONFIG = struct.Struct("<BH")

assert _CMD.size == 25
assert _FEEDBACK.size == 54
assert _STATUS.size == 20
assert _HEARTBEAT.size == 8
assert _CONFIG.size == 3

CMD_SIZE = _CMD.size
FEEDBACK_SIZE = _FEEDBACK.size
STATUS_SIZE = _STATUS.size
ESTOP_SIZE = _ESTOP.size
RESET_SIZE = _RESET.size
HEARTBEAT_SIZE = _HEARTBEAT.size
CONFIG_SIZE = _CONFIG.size


class PayloadError(ValueError):
    """Raised when a payload has the wrong size or an out-of-range field."""


@dataclass
class MotorCommandData:
    enable_mask: int = 0
    target_rpm: List[int] = field(default_factory=lambda: [0] * MOTOR_COUNT)
    duty_permille: List[int] = field(default_factory=lambda: [0] * MOTOR_COUNT)


@dataclass
class MotorFeedbackData:
    timestamp_ms: int
    measured_rpm: List[int]
    encoder_counts: List[int]
    applied_duty_permille: List[int]
    encoder_valid_mask: int
    enabled_mask: int


@dataclass
class MotorStatusData:
    uptime_ms: int
    state: int
    enabled_mask: int
    fault_mask: int
    configured_mask: int
    command_age_ms: int
    watchdog_timeout_ms: int
    command_timeout_ms: int
    consecutive_errors: int
    last_good_seq: int
    watchdog_remaining_ms: int


@dataclass
class HeartbeatData:
    uptime_ms: int
    state: int


@dataclass
class ConfigurationData:
    opcode: int
    value: int


def _check_u8(value: int, name: str) -> None:
    if not 0 <= int(value) <= 0xFF:
        raise PayloadError(f"{name} out of uint8 range")


def _check_i16(value: int, name: str) -> None:
    if not -32768 <= int(value) <= 32767:
        raise PayloadError(f"{name} out of int16 range")


def _check_sequence(values, name: str) -> None:
    if len(values) != MOTOR_COUNT:
        raise PayloadError(f"{name} must contain exactly {MOTOR_COUNT} values")


def encode_motor_command(command: MotorCommandData) -> bytes:
    _check_sequence(command.target_rpm, "target_rpm")
    _check_sequence(command.duty_permille, "duty_permille")
    _check_u8(command.enable_mask, "enable_mask")
    if command.enable_mask & ~0x3F:
        raise PayloadError("enable_mask has bits outside the six motors")
    for i, duty in enumerate(command.duty_permille):
        _check_i16(duty, f"duty_permille[{i}]")
        if duty < -1000 or duty > 1000:
            raise PayloadError(f"duty_permille[{i}] outside -1000..1000")
    for i, rpm in enumerate(command.target_rpm):
        _check_i16(rpm, f"target_rpm[{i}]")
    return _CMD.pack(
        command.enable_mask,
        *[int(v) for v in command.target_rpm],
        *[int(v) for v in command.duty_permille],
    )


def decode_motor_command(payload: bytes) -> MotorCommandData:
    if len(payload) != CMD_SIZE:
        raise PayloadError(f"MOTOR_COMMAND payload must be {CMD_SIZE} bytes")
    values = _CMD.unpack(payload)
    enable_mask = values[0]
    if enable_mask & ~0x3F:
        raise PayloadError("enable_mask has bits outside the six motors")
    rpm = list(values[1:7])
    duty = list(values[7:13])
    for i, value in enumerate(duty):
        if value < -1000 or value > 1000:
            raise PayloadError(f"duty_permille[{i}] outside -1000..1000")
    return MotorCommandData(enable_mask=enable_mask, target_rpm=rpm, duty_permille=duty)


def encode_motor_feedback(feedback: MotorFeedbackData) -> bytes:
    _check_sequence(feedback.measured_rpm, "measured_rpm")
    _check_sequence(feedback.encoder_counts, "encoder_counts")
    _check_sequence(feedback.applied_duty_permille, "applied_duty_permille")
    return _FEEDBACK.pack(
        int(feedback.timestamp_ms) & 0xFFFFFFFF,
        *[int(v) for v in feedback.measured_rpm],
        *[int(v) for v in feedback.encoder_counts],
        *[int(v) for v in feedback.applied_duty_permille],
        int(feedback.encoder_valid_mask) & 0xFF,
        int(feedback.enabled_mask) & 0xFF,
    )


def decode_motor_feedback(payload: bytes) -> MotorFeedbackData:
    if len(payload) != FEEDBACK_SIZE:
        raise PayloadError(f"MOTOR_FEEDBACK payload must be {FEEDBACK_SIZE} bytes")
    values = _FEEDBACK.unpack(payload)
    return MotorFeedbackData(
        timestamp_ms=values[0],
        measured_rpm=list(values[1:7]),
        encoder_counts=list(values[7:13]),
        applied_duty_permille=list(values[13:19]),
        encoder_valid_mask=values[19],
        enabled_mask=values[20],
    )


def encode_motor_status(status: MotorStatusData) -> bytes:
    return _STATUS.pack(
        int(status.uptime_ms) & 0xFFFFFFFF,
        int(status.state) & 0xFF,
        int(status.enabled_mask) & 0xFF,
        int(status.fault_mask) & 0xFF,
        int(status.configured_mask) & 0xFF,
        int(status.command_age_ms) & 0xFFFF,
        int(status.watchdog_timeout_ms) & 0xFFFF,
        int(status.command_timeout_ms) & 0xFFFF,
        int(status.consecutive_errors) & 0xFFFF,
        int(status.last_good_seq) & 0xFFFF,
        int(status.watchdog_remaining_ms) & 0xFFFF,
    )


def decode_motor_status(payload: bytes) -> MotorStatusData:
    if len(payload) != STATUS_SIZE:
        raise PayloadError(f"MOTOR_STATUS payload must be {STATUS_SIZE} bytes")
    v = _STATUS.unpack(payload)
    return MotorStatusData(
        uptime_ms=v[0],
        state=v[1],
        enabled_mask=v[2],
        fault_mask=v[3],
        configured_mask=v[4],
        command_age_ms=v[5],
        watchdog_timeout_ms=v[6],
        command_timeout_ms=v[7],
        consecutive_errors=v[8],
        last_good_seq=v[9],
        watchdog_remaining_ms=v[10],
    )


def encode_emergency_stop(engage: bool) -> bytes:
    return _ESTOP.pack(1 if engage else 0)


def decode_emergency_stop(payload: bytes) -> bool:
    if len(payload) != ESTOP_SIZE or payload[0] not in (0, 1):
        raise PayloadError("invalid EMERGENCY_STOP payload")
    return payload[0] == 1


def encode_reset_fault(clear_estop: bool = True, clear_faults: bool = True) -> bytes:
    return _RESET.pack(1 if clear_estop else 0, 1 if clear_faults else 0)


def decode_reset_fault(payload: bytes) -> Tuple[bool, bool]:
    if len(payload) != RESET_SIZE or payload[0] not in (0, 1) or payload[1] not in (0, 1):
        raise PayloadError("invalid RESET_FAULT payload")
    return payload[0] == 1, payload[1] == 1


def encode_heartbeat(uptime_ms: int, state: int) -> bytes:
    return _HEARTBEAT.pack(int(uptime_ms) & 0xFFFFFFFF, int(state) & 0xFF)


def decode_heartbeat(payload: bytes) -> HeartbeatData:
    if len(payload) != HEARTBEAT_SIZE:
        raise PayloadError(f"HEARTBEAT payload must be {HEARTBEAT_SIZE} bytes")
    uptime_ms, state = _HEARTBEAT.unpack(payload)
    return HeartbeatData(uptime_ms=uptime_ms, state=state)


def encode_configuration(opcode: int, value: int = 0) -> bytes:
    _check_u8(opcode, "opcode")
    if not 0 <= int(value) <= 0xFFFF:
        raise PayloadError("configuration value out of uint16 range")
    return _CONFIG.pack(opcode, int(value))


def decode_configuration(payload: bytes) -> ConfigurationData:
    if len(payload) != CONFIG_SIZE:
        raise PayloadError(f"CONFIGURATION payload must be {CONFIG_SIZE} bytes")
    opcode, value = _CONFIG.unpack(payload)
    return ConfigurationData(opcode=opcode, value=value)
