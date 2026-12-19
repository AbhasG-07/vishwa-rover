"""Payload codecs for the ESP32 science-module serial protocol."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Tuple

MSG_SERVO_COMMAND = 1
MSG_SERVO_STATUS = 2
MSG_PUMP_COMMAND = 3
MSG_PUMP_STATUS = 4
MSG_EMERGENCY_STOP = 5
MSG_RESET_FAULT = 6
MSG_HEARTBEAT = 7

STATE_BOOT_SAFE = 0
STATE_ACTIVE = 1
STATE_ESTOP_LATCHED = 2
STATE_WATCHDOG_LATCHED = 3
STATE_OFFLINE = 254
STATE_CONNECTING = 255

STATE_NAMES = {
    STATE_BOOT_SAFE: "BOOT_SAFE",
    STATE_ACTIVE: "ACTIVE",
    STATE_ESTOP_LATCHED: "ESTOP_LATCHED",
    STATE_WATCHDOG_LATCHED: "WATCHDOG_LATCHED",
    STATE_OFFLINE: "OFFLINE",
    STATE_CONNECTING: "CONNECTING",
}

SERVO_CMD_DIRECT_ANGLE = 0
SERVO_CMD_PRESET_1 = 1
SERVO_CMD_PRESET_2 = 2
SERVO_CMD_PRESET_3 = 3
SERVO_CMD_HOLD = 4
SERVO_CMD_DETACH = 5
SERVO_CMD_SAFE = 6

PUMP_ACTION_OFF = 0
PUMP_ACTION_ON = 1
PUMP_ACTION_ALL_OFF = 2

SERVO_COUNT = 3
PUMP_COUNT = 5
SERVO_STATE_NAMES = {
    0: "UNKNOWN",
    1: "AT_TARGET",
    2: "MOVING",
    3: "DETACHED",
    4: "UNCONFIGURED",
}

_SERVO_CMD = struct.Struct("<BBh")
_SERVO_STATUS = struct.Struct("<I3f3f3B2B")
_PUMP_CMD = struct.Struct("<BB")
_PUMP_STATUS = struct.Struct("<I7B")
_ESTOP = struct.Struct("<B")
_RESET = struct.Struct("<BB")
_HEARTBEAT = struct.Struct("<IB3x")

assert _SERVO_CMD.size == 4
assert _SERVO_STATUS.size == 33
assert _PUMP_CMD.size == 2
assert _PUMP_STATUS.size == 11
assert _HEARTBEAT.size == 8


class PayloadError(ValueError):
    """Raised when a payload has the wrong size or an invalid field."""


@dataclass
class ServoCommandData:
    servo_id: int
    command: int
    angle_cdeg: int = 0


@dataclass
class ServoStatusData:
    timestamp_ms: int
    position_deg: List[float]
    target_deg: List[float]
    state: List[int]
    attached_mask: int
    fault_mask: int


@dataclass
class PumpCommandData:
    pump_id: int
    action: int


@dataclass
class PumpStatusData:
    timestamp_ms: int
    on_mask: int
    relay_mask: int
    fault_mask: int
    configured_mask: int
    state: int
    estop_latched: bool
    watchdog_latched: bool


@dataclass
class HeartbeatData:
    uptime_ms: int
    state: int


def encode_servo_command(command: ServoCommandData) -> bytes:
    if not 0 <= int(command.servo_id) <= SERVO_COUNT:
        raise PayloadError("servo_id must be 0 (all) or 1..3")
    if not 0 <= int(command.command) <= SERVO_CMD_SAFE:
        raise PayloadError("servo command must be 0..6")
    if not -32768 <= int(command.angle_cdeg) <= 32767:
        raise PayloadError("angle_cdeg out of int16 range")
    if command.command == SERVO_CMD_DIRECT_ANGLE and not 0 <= command.angle_cdeg <= 18000:
        raise PayloadError("direct servo angle must be within 0..180.00 degrees")
    return _SERVO_CMD.pack(int(command.servo_id), int(command.command), int(command.angle_cdeg))


def decode_servo_command(payload: bytes) -> ServoCommandData:
    if len(payload) != _SERVO_CMD.size:
        raise PayloadError("SERVO_COMMAND payload must be 4 bytes")
    servo_id, command, angle = _SERVO_CMD.unpack(payload)
    if servo_id > SERVO_COUNT or command > SERVO_CMD_SAFE:
        raise PayloadError("invalid servo id or command")
    if command == SERVO_CMD_DIRECT_ANGLE and not 0 <= angle <= 18000:
        raise PayloadError("direct servo angle outside 0..180.00 degrees")
    return ServoCommandData(servo_id=servo_id, command=command, angle_cdeg=angle)


def encode_servo_status(status: ServoStatusData) -> bytes:
    if not (
        len(status.position_deg) == SERVO_COUNT
        and len(status.target_deg) == SERVO_COUNT
        and len(status.state) == SERVO_COUNT
    ):
        raise PayloadError("servo status arrays must each contain 3 entries")
    return _SERVO_STATUS.pack(
        int(status.timestamp_ms) & 0xFFFFFFFF,
        *[float(v) for v in status.position_deg],
        *[float(v) for v in status.target_deg],
        *[int(v) & 0xFF for v in status.state],
        int(status.attached_mask) & 0xFF,
        int(status.fault_mask) & 0xFF,
    )


def decode_servo_status(payload: bytes) -> ServoStatusData:
    if len(payload) != _SERVO_STATUS.size:
        raise PayloadError("SERVO_STATUS payload must be 33 bytes")
    v = _SERVO_STATUS.unpack(payload)
    return ServoStatusData(
        timestamp_ms=v[0],
        position_deg=list(v[1:4]),
        target_deg=list(v[4:7]),
        state=list(v[7:10]),
        attached_mask=v[10],
        fault_mask=v[11],
    )


def encode_pump_command(command: PumpCommandData) -> bytes:
    if not 0 <= int(command.pump_id) <= PUMP_COUNT:
        raise PayloadError("pump_id must be 0 (all) or 1..5")
    if int(command.action) not in (PUMP_ACTION_OFF, PUMP_ACTION_ON, PUMP_ACTION_ALL_OFF):
        raise PayloadError("invalid pump action")
    if command.action != PUMP_ACTION_ALL_OFF and command.pump_id == 0:
        raise PayloadError("ON/OFF requires an individual pump_id 1..5")
    return _PUMP_CMD.pack(int(command.pump_id), int(command.action))


def decode_pump_command(payload: bytes) -> PumpCommandData:
    if len(payload) != _PUMP_CMD.size:
        raise PayloadError("PUMP_COMMAND payload must be 2 bytes")
    pump_id, action = _PUMP_CMD.unpack(payload)
    if pump_id > PUMP_COUNT or action > PUMP_ACTION_ALL_OFF:
        raise PayloadError("invalid pump id or action")
    if action != PUMP_ACTION_ALL_OFF and pump_id == 0:
        raise PayloadError("ON/OFF requires an individual pump_id 1..5")
    return PumpCommandData(pump_id=pump_id, action=action)


def encode_pump_status(status: PumpStatusData) -> bytes:
    return _PUMP_STATUS.pack(
        int(status.timestamp_ms) & 0xFFFFFFFF,
        int(status.on_mask) & 0x1F,
        int(status.relay_mask) & 0x1F,
        int(status.fault_mask) & 0x1F,
        int(status.configured_mask) & 0x1F,
        int(status.state) & 0xFF,
        1 if status.estop_latched else 0,
        1 if status.watchdog_latched else 0,
    )


def decode_pump_status(payload: bytes) -> PumpStatusData:
    if len(payload) != _PUMP_STATUS.size:
        raise PayloadError("PUMP_STATUS payload must be 11 bytes")
    v = _PUMP_STATUS.unpack(payload)
    return PumpStatusData(
        timestamp_ms=v[0],
        on_mask=v[1],
        relay_mask=v[2],
        fault_mask=v[3],
        configured_mask=v[4],
        state=v[5],
        estop_latched=bool(v[6]),
        watchdog_latched=bool(v[7]),
    )


def encode_emergency_stop(engage: bool) -> bytes:
    return _ESTOP.pack(1 if engage else 0)


def decode_emergency_stop(payload: bytes) -> bool:
    if len(payload) != 1 or payload[0] not in (0, 1):
        raise PayloadError("invalid EMERGENCY_STOP payload")
    return payload[0] == 1


def encode_reset_fault(clear_estop: bool = True, clear_faults: bool = True) -> bytes:
    return _RESET.pack(1 if clear_estop else 0, 1 if clear_faults else 0)


def decode_reset_fault(payload: bytes) -> Tuple[bool, bool]:
    if len(payload) != 2 or payload[0] not in (0, 1) or payload[1] not in (0, 1):
        raise PayloadError("invalid RESET_FAULT payload")
    return payload[0] == 1, payload[1] == 1


def encode_heartbeat(uptime_ms: int, state: int) -> bytes:
    return _HEARTBEAT.pack(int(uptime_ms) & 0xFFFFFFFF, int(state) & 0xFF)


def decode_heartbeat(payload: bytes) -> HeartbeatData:
    if len(payload) != _HEARTBEAT.size:
        raise PayloadError("HEARTBEAT payload must be 8 bytes")
    uptime_ms, state = _HEARTBEAT.unpack(payload)
    return HeartbeatData(uptime_ms=uptime_ms, state=state)
