"""Validation helpers for science servo/pump commands (no ROS dependency)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

SERVO_COUNT = 3
PUMP_COUNT = 5

SERVO_DIRECT_ANGLE = 0
SERVO_PRESET_1 = 1
SERVO_PRESET_2 = 2
SERVO_PRESET_3 = 3
SERVO_HOLD = 4
SERVO_DETACH = 5
SERVO_SAFE = 6

PUMP_ACTION_OFF = 0
PUMP_ACTION_ON = 1
PUMP_ACTION_ALL_OFF = 2


class ScienceConfigError(ValueError):
    pass


@dataclass(frozen=True)
class ScienceConfig:
    servo_min_deg: tuple
    servo_max_deg: tuple

    @classmethod
    def from_params(cls, p: dict) -> "ScienceConfig":
        return cls(
            servo_min_deg=tuple(float(v) for v in p["servo_min_deg"]),
            servo_max_deg=tuple(float(v) for v in p["servo_max_deg"]),
        )

    def validate(self) -> None:
        if len(self.servo_min_deg) != SERVO_COUNT or len(self.servo_max_deg) != SERVO_COUNT:
            raise ScienceConfigError("servo_min_deg and servo_max_deg must each contain 3 values")
        for i in range(SERVO_COUNT):
            lo, hi = self.servo_min_deg[i], self.servo_max_deg[i]
            if not (math.isfinite(lo) and math.isfinite(hi)):
                raise ScienceConfigError(f"servo {i + 1} limits must be finite")
            if lo < 0.0 or hi > 180.0 or lo >= hi:
                raise ScienceConfigError(
                    f"servo {i + 1} limits must satisfy 0 <= min < max <= 180 (got {lo}, {hi})"
                )


def servo_targets(servo_id: int) -> list:
    if servo_id == 0:
        return [0, 1, 2]
    if 1 <= servo_id <= SERVO_COUNT:
        return [servo_id - 1]
    return []


def validate_servo_command(servo_id: int, command: int, angle_deg: float, cfg: ScienceConfig) -> Optional[str]:
    """Return None when valid, otherwise a human-readable rejection reason."""
    if not 0 <= servo_id <= SERVO_COUNT:
        return f"servo_id must be 0 (all) or 1..{SERVO_COUNT}, got {servo_id}"
    if command not in (0, 1, 2, 3, 4, 5, 6):
        return f"servo command must be 0..6, got {command}"
    if command == SERVO_DIRECT_ANGLE:
        if not isinstance(angle_deg, (int, float)) or not math.isfinite(float(angle_deg)):
            return "direct servo angle must be finite"
        for index in servo_targets(servo_id):
            lo, hi = cfg.servo_min_deg[index], cfg.servo_max_deg[index]
            if not lo <= float(angle_deg) <= hi:
                return (
                    f"angle {float(angle_deg):.2f} deg outside configured limits "
                    f"[{lo:.2f}, {hi:.2f}] for servo {index + 1}"
                )
    return None


def validate_pump_command(pump_id: int, action: int) -> Optional[str]:
    if action not in (PUMP_ACTION_OFF, PUMP_ACTION_ON, PUMP_ACTION_ALL_OFF):
        return f"pump action must be 0 (OFF), 1 (ON) or 2 (ALL_OFF), got {action}"
    if not 0 <= pump_id <= PUMP_COUNT:
        return f"pump_id must be 0 (all) or 1..{PUMP_COUNT}, got {pump_id}"
    if action != PUMP_ACTION_ALL_OFF and pump_id == 0:
        return "ON/OFF requires pump_id 1..5"
    return None


def pump_bit(pump_id: int) -> int:
    return 1 << (pump_id - 1)
