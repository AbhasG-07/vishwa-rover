"""Pure-Python six-wheel skid-steer kinematics, ramping and odometry helpers."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

MOTOR_COUNT = 6
SIDE_LEFT = 0
SIDE_RIGHT = 1


class ConfigError(ValueError):
    """Configuration is incomplete, inconsistent or uses placeholder zeros."""


@dataclass(frozen=True)
class DriveConfig:
    wheel_radius_m: float
    track_width_m: float
    skid_steer_track_scale: float
    wheel_sides: Tuple[int, ...]
    motor_polarity: Tuple[int, ...]
    max_wheel_rpm: float
    max_linear_velocity_mps: float
    max_angular_velocity_radps: float
    max_linear_accel_mps2: float
    max_linear_decel_mps2: float
    max_angular_accel_radps2: float
    max_angular_decel_radps2: float
    max_duty_permille: int
    cmd_linear_deadband_mps: float
    cmd_angular_deadband_radps: float

    @classmethod
    def from_params(cls, p: dict) -> "DriveConfig":
        return cls(
            wheel_radius_m=float(p["wheel_radius_m"]),
            track_width_m=float(p["track_width_m"]),
            skid_steer_track_scale=float(p["skid_steer_track_scale"]),
            wheel_sides=tuple(int(v) for v in p["wheel_sides"]),
            motor_polarity=tuple(int(v) for v in p["motor_polarity"]),
            max_wheel_rpm=float(p["max_wheel_rpm"]),
            max_linear_velocity_mps=float(p["max_linear_velocity_mps"]),
            max_angular_velocity_radps=float(p["max_angular_velocity_radps"]),
            max_linear_accel_mps2=float(p["max_linear_accel_mps2"]),
            max_linear_decel_mps2=float(p["max_linear_decel_mps2"]),
            max_angular_accel_radps2=float(p["max_angular_accel_radps2"]),
            max_angular_decel_radps2=float(p["max_angular_decel_radps2"]),
            max_duty_permille=int(p["max_duty_permille"]),
            cmd_linear_deadband_mps=float(p["cmd_linear_deadband_mps"]),
            cmd_angular_deadband_radps=float(p["cmd_angular_deadband_radps"]),
        )

    @property
    def effective_track_width_m(self) -> float:
        return self.track_width_m * self.skid_steer_track_scale

    def validate(self) -> None:
        errors: List[str] = []
        for name in (
            "wheel_radius_m",
            "track_width_m",
            "skid_steer_track_scale",
            "max_wheel_rpm",
            "max_linear_velocity_mps",
            "max_angular_velocity_radps",
            "max_linear_accel_mps2",
            "max_linear_decel_mps2",
            "max_angular_accel_radps2",
            "max_angular_decel_radps2",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                errors.append(f"{name} must be a finite number > 0 (got {value})")
        if not 1 <= self.max_duty_permille <= 1000:
            errors.append("max_duty_permille must be in 1..1000")
        if self.cmd_linear_deadband_mps < 0.0 or self.cmd_angular_deadband_radps < 0.0:
            errors.append("deadbands must be >= 0")
        if len(self.wheel_sides) != MOTOR_COUNT:
            errors.append(f"wheel_sides must contain {MOTOR_COUNT} entries")
        elif any(side not in (SIDE_LEFT, SIDE_RIGHT) for side in self.wheel_sides):
            errors.append("wheel_sides entries must be 0 (left) or 1 (right)")
        elif not any(s == SIDE_LEFT for s in self.wheel_sides) or not any(s == SIDE_RIGHT for s in self.wheel_sides):
            errors.append("wheel_sides must contain at least one left and one right motor")
        if len(self.motor_polarity) != MOTOR_COUNT:
            errors.append(f"motor_polarity must contain {MOTOR_COUNT} entries")
        elif any(p not in (-1, 1) for p in self.motor_polarity):
            errors.append("motor_polarity entries must be +1 or -1")
        if errors:
            raise ConfigError("; ".join(errors))


class SkidSteerKinematics:
    """Configurable skid-steer kinematics for six or fewer drive motors.

    ROS convention (REP-103): +x forward, +z up, positive angular velocity is a
    counter-clockwise (left) turn. A positive wheel RPM drives the wheel forward.
    """

    def __init__(self, config: DriveConfig) -> None:
        config.validate()
        self.cfg = config

    def clamp_command(self, linear_mps: float, angular_radps: float) -> Tuple[float, float]:
        if not math.isfinite(linear_mps) or not math.isfinite(angular_radps):
            return 0.0, 0.0
        v = max(-self.cfg.max_linear_velocity_mps, min(self.cfg.max_linear_velocity_mps, float(linear_mps)))
        w = max(-self.cfg.max_angular_velocity_radps, min(self.cfg.max_angular_velocity_radps, float(angular_radps)))
        if abs(v) < self.cfg.cmd_linear_deadband_mps:
            v = 0.0
        if abs(w) < self.cfg.cmd_angular_deadband_radps:
            w = 0.0
        return v, w

    def wheel_rpm(self, linear_mps: float, angular_radps: float) -> List[float]:
        """Wheel-forward RPM per side before saturation/motor polarity."""
        half_track = self.cfg.effective_track_width_m / 2.0
        v_left = linear_mps - angular_radps * half_track
        v_right = linear_mps + angular_radps * half_track
        metres_per_min = 2.0 * math.pi * self.cfg.wheel_radius_m
        left_rpm = v_left * 60.0 / metres_per_min
        right_rpm = v_right * 60.0 / metres_per_min
        rpms = [left_rpm if side == SIDE_LEFT else right_rpm for side in self.cfg.wheel_sides]
        peak = max(abs(r) for r in rpms)
        if peak > self.cfg.max_wheel_rpm:
            scale = self.cfg.max_wheel_rpm / peak
            rpms = [r * scale for r in rpms]
        return rpms

    def motor_targets(self, linear_mps: float, angular_radps: float) -> Tuple[List[float], List[int], int]:
        """Return (target_rpm[6], duty_permille[6], enable_mask) in motor convention."""
        wheel_rpms = self.wheel_rpm(linear_mps, angular_radps)
        target_rpm: List[float] = []
        duty: List[int] = []
        enable_mask = 0
        for i, wheel_rpm in enumerate(wheel_rpms):
            motor_rpm = wheel_rpm * self.cfg.motor_polarity[i]
            target_rpm.append(motor_rpm)
            d = int(round(motor_rpm / self.cfg.max_wheel_rpm * self.cfg.max_duty_permille))
            d = max(-self.cfg.max_duty_permille, min(self.cfg.max_duty_permille, d))
            if abs(motor_rpm) < 1e-9:
                d = 0
            duty.append(d)
            if abs(motor_rpm) > 1e-6:
                enable_mask |= 1 << i
        return target_rpm, duty, enable_mask

    def body_twist_from_feedback(
        self, measured_rpm: Sequence[float], encoder_valid_mask: int
    ) -> Optional[Tuple[float, float]]:
        """Convert measured wheel RPM to (v, w), or None if a side lacks valid encoders."""
        if len(measured_rpm) != MOTOR_COUNT:
            return None
        sums = {SIDE_LEFT: 0.0, SIDE_RIGHT: 0.0}
        counts = {SIDE_LEFT: 0, SIDE_RIGHT: 0}
        for i, side in enumerate(self.cfg.wheel_sides):
            if not (encoder_valid_mask & (1 << i)):
                continue
            wheel_rpm = float(measured_rpm[i]) * self.cfg.motor_polarity[i]
            sums[side] += wheel_rpm
            counts[side] += 1
        if counts[SIDE_LEFT] == 0 or counts[SIDE_RIGHT] == 0:
            return None
        left_rpm = sums[SIDE_LEFT] / counts[SIDE_LEFT]
        right_rpm = sums[SIDE_RIGHT] / counts[SIDE_RIGHT]
        left_mps = left_rpm * 2.0 * math.pi * self.cfg.wheel_radius_m / 60.0
        right_mps = right_rpm * 2.0 * math.pi * self.cfg.wheel_radius_m / 60.0
        linear = 0.5 * (left_mps + right_mps)
        angular = (right_mps - left_mps) / self.cfg.effective_track_width_m
        return linear, angular

    @staticmethod
    def integrate_odometry(
        x: float, y: float, yaw: float, linear: float, angular: float, dt: float
    ) -> Tuple[float, float, float]:
        """Midpoint integration on SE(2)."""
        ds = linear * dt
        dyaw = angular * dt
        mid = yaw + 0.5 * dyaw
        return x + ds * math.cos(mid), y + ds * math.sin(mid), math.atan2(math.sin(yaw + dyaw), math.cos(yaw + dyaw))


class VelocityRamp:
    """Independent linear/angular acceleration and deceleration limiting."""

    def __init__(self, config: DriveConfig, immediate_zero_on_zero: bool = True) -> None:
        self.cfg = config
        self.immediate_zero_on_zero = immediate_zero_on_zero
        self.linear = 0.0
        self.angular = 0.0

    def reset(self) -> None:
        self.linear = 0.0
        self.angular = 0.0

    def _rate(self, current: float, target: float, dt: float, accel: float, decel: float) -> float:
        if dt <= 0.0:
            return current
        if target == 0.0 and self.immediate_zero_on_zero:
            return 0.0
        # Reducing speed magnitude, or reversing direction, uses the deceleration limit.
        if current != 0.0 and (target == 0.0 or (target > 0.0) != (current > 0.0) or abs(target) < abs(current)):
            max_delta = decel * dt
        else:
            max_delta = accel * dt
        delta = target - current
        # When crossing through zero from one sign to the other, deceleration
        # governs the whole ramp (a reversal is not an acceleration event).
        if delta > max_delta:
            delta = max_delta
        elif delta < -max_delta:
            delta = -max_delta
        return current + delta

    def step(self, target_linear: float, target_angular: float, dt: float) -> Tuple[float, float]:
        v_target = max(-self.cfg.max_linear_velocity_mps, min(self.cfg.max_linear_velocity_mps, float(target_linear)))
        w_target = max(-self.cfg.max_angular_velocity_radps, min(self.cfg.max_angular_velocity_radps, float(target_angular)))
        if not math.isfinite(v_target):
            v_target = 0.0
        if not math.isfinite(w_target):
            w_target = 0.0
        if abs(v_target) < self.cfg.cmd_linear_deadband_mps:
            v_target = 0.0
        if abs(w_target) < self.cfg.cmd_angular_deadband_radps:
            w_target = 0.0
        self.linear = self._rate(
            self.linear, v_target, dt, self.cfg.max_linear_accel_mps2, self.cfg.max_linear_decel_mps2
        )
        self.angular = self._rate(
            self.angular, w_target, dt, self.cfg.max_angular_accel_radps2, self.cfg.max_angular_decel_radps2
        )
        return self.linear, self.angular
