"""Six-motor skid-steer velocity controller and wheel-odometry node."""

from __future__ import annotations

import math
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import EmergencyStop, SafetyState, WheelCommand, WheelFeedback

from .kinematics import ConfigError, DriveConfig, SkidSteerKinematics, VelocityRamp

_PARAM_DEFAULTS = {
    "control_frequency_hz": 50.0,
    "cmd_vel_timeout_s": 0.25,
    "cmd_linear_deadband_mps": 0.005,
    "cmd_angular_deadband_radps": 0.005,
    "wheel_radius_m": 0.10,
    "track_width_m": 0.60,
    "skid_steer_track_scale": 1.0,
    "wheel_sides": [0, 0, 0, 1, 1, 1],
    "motor_polarity": [1, 1, 1, 1, 1, 1],
    "max_wheel_rpm": 100.0,
    "max_linear_velocity_mps": 0.5,
    "max_angular_velocity_radps": 0.8,
    "max_linear_accel_mps2": 0.5,
    "max_linear_decel_mps2": 0.8,
    "max_angular_accel_radps2": 1.0,
    "max_angular_decel_radps2": 1.5,
    "max_duty_permille": 900,
    "zero_command_is_immediate_stop": True,
    "feedback_timeout_s": 0.5,
    "odometry_rate_hz": 20.0,
    "odom_frame_id": "odom",
    "base_frame_id": "base_link",
    "odom_pose_cov_xy": 0.05,
    "odom_pose_cov_yaw": 0.10,
    "odom_twist_cov_v": 0.05,
    "odom_twist_cov_w": 0.10,
    "require_safety_state": True,
    "safety_state_timeout_s": 0.6,
    "require_feedback_for_motion": False,
}


class MotorControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("motor_controller")
        params = {name: self.declare_parameter(name, default).value for name, default in _PARAM_DEFAULTS.items()}
        try:
            self.drive_config = DriveConfig.from_params(params)
            self.drive_config.validate()
            if self.drive_config.max_wheel_rpm <= 0:
                raise ConfigError("max_wheel_rpm must be > 0")
            Kinematics = SkidSteerKinematics(self.drive_config)
        except (ConfigError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"Invalid motor_controller configuration: {exc}") from exc
        self.kinematics = Kinematics
        self.control_rate_hz = float(params["control_frequency_hz"])
        self.cmd_timeout_s = float(params["cmd_vel_timeout_s"])
        self.feedback_timeout_s = float(params["feedback_timeout_s"])
        self.odometry_rate_hz = float(params["odometry_rate_hz"])
        self.immediate_zero = bool(params["zero_command_is_immediate_stop"])
        self.require_safety = bool(params["require_safety_state"])
        self.safety_timeout_s = float(params["safety_state_timeout_s"])
        self.require_feedback_for_motion = bool(params["require_feedback_for_motion"])
        self.odom_frame = str(params["odom_frame_id"])
        self.base_frame = str(params["base_frame_id"])
        for name, value in (
            ("control_frequency_hz", self.control_rate_hz),
            ("cmd_vel_timeout_s", self.cmd_timeout_s),
            ("feedback_timeout_s", self.feedback_timeout_s),
            ("odometry_rate_hz", self.odometry_rate_hz),
            ("safety_state_timeout_s", self.safety_timeout_s),
        ):
            if value <= 0.0 or not math.isfinite(value):
                raise RuntimeError(f"{name} must be a finite value > 0")

        self.ramp = VelocityRamp(self.drive_config, immediate_zero_on_zero=self.immediate_zero)

        self.command_pub = self.create_publisher(
            WheelCommand, "/wheel/commands", qos_profile("command_latest")
        )
        self.odometry_pub = self.create_publisher(
            Odometry, "/wheel/odometry", qos_profile("telemetry")
        )
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, qos_profile("command_latest"))
        self.create_subscription(
            WheelFeedback, "/wheel/feedback", self._on_feedback, qos_profile("telemetry")
        )
        self.create_subscription(
            SafetyState, "/rover/safety_state", self._on_safety_state, qos_profile("state_latched")
        )
        self.create_subscription(
            EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched")
        )

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.cmd_seen = False
        self.cmd_time = 0.0
        self.safety_state: Optional[SafetyState] = None
        self.safety_time = 0.0
        self.estop: Optional[EmergencyStop] = None
        self.estop_time = 0.0
        self._timeout_logged = False
        self._no_safety_logged = False
        self._feedback_required_logged = False
        self._last_control_time: Optional[float] = None
        self.command_sequence = 0

        # Odometry state. Pose only changes when valid encoder feedback exists.
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self._last_feedback_time: Optional[float] = None
        self._last_valid_feedback_time: Optional[float] = None
        self._last_twist: Optional[Tuple[float, float]] = None
        self._odom_unavailable_log_time = 0.0
        self._odom_stale_logged = False

        self.create_timer(1.0 / self.control_rate_hz, self._on_control)
        self.create_timer(1.0 / self.odometry_rate_hz, self._publish_odometry)
        self.get_logger().info(
            f"Motor controller ready: {self.control_rate_hz:.1f} Hz, "
            f"R={self.drive_config.wheel_radius_m} m, B_eff={self.drive_config.effective_track_width_m} m, "
            f"max_wheel_rpm={self.drive_config.max_wheel_rpm}, require_safety={self.require_safety}"
        )

    # ------------------------------------------------------------------ callbacks
    def _on_cmd_vel(self, msg: Twist) -> None:
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not math.isfinite(v) or not math.isfinite(w):
            self.get_logger().warning("Rejected non-finite /cmd_vel; treating as zero")
            v, w = 0.0, 0.0
        self.cmd_v = v
        self.cmd_w = w
        self.cmd_time = time.monotonic()
        self.cmd_seen = True
        self._timeout_logged = False

    def _on_feedback(self, msg: WheelFeedback) -> None:
        if len(msg.measured_rpm) != 6:
            self.get_logger().error("Ignored /wheel/feedback with wrong array length")
            return
        now = time.monotonic()
        dt: Optional[float] = None
        if self._last_feedback_time is not None:
            dt = now - self._last_feedback_time
        self._last_feedback_time = now
        twist = self.kinematics.body_twist_from_feedback(msg.measured_rpm, int(msg.encoder_valid_mask))
        if twist is None:
            self._last_twist = None
            if now - self._odom_unavailable_log_time >= 5.0:
                self._odom_unavailable_log_time = now
                self.get_logger().warning(
                    "Odometry unavailable: valid encoder feedback is required for at least one motor "
                    "on each side (encoder_valid_mask has no usable data). No synthetic odometry is generated."
                )
            return

        if dt is not None and 0.0 < dt <= self.feedback_timeout_s:
            self.odom_x, self.odom_y, self.odom_yaw = self.kinematics.integrate_odometry(
                self.odom_x, self.odom_y, self.odom_yaw, twist[0], twist[1], dt
            )
        self._last_twist = twist
        self._last_valid_feedback_time = now
        self._odom_stale_logged = False

    def _on_safety_state(self, msg: SafetyState) -> None:
        self.safety_state = msg
        self.safety_time = time.monotonic()

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg
        self.estop_time = time.monotonic()

    # ------------------------------------------------------------------ control
    def _safety_ok(self, now: float) -> bool:
        if not self.require_safety:
            return True
        if self.safety_state is None or self.estop is None:
            return False
        if now - self.safety_time > self.safety_timeout_s or now - self.estop_time > self.safety_timeout_s:
            return False
        return (
            bool(self.safety_state.motion_allowed)
            and not bool(self.safety_state.estop_latched)
            and not bool(self.estop.latched)
            and not bool(self.estop.active)
        )

    def _feedback_fresh_ok(self, now: float) -> bool:
        if not self.require_feedback_for_motion or not self.require_safety:
            return True
        return (
            self._last_valid_feedback_time is not None
            and (now - self._last_valid_feedback_time) <= self.feedback_timeout_s
        )

    def _on_control(self) -> None:
        now = time.monotonic()
        if self._last_control_time is None:
            dt = 1.0 / self.control_rate_hz
        else:
            dt = min(max(now - self._last_control_time, 0.0), 0.1)
        self._last_control_time = now

        safe = self._safety_ok(now)
        if not safe and not self._no_safety_logged:
            self._no_safety_logged = True
            self.get_logger().warning("Safety state missing/stale or stop latched: wheel commands forced to zero")
        elif safe and self._no_safety_logged:
            self._no_safety_logged = False
            self.get_logger().info("Safety state valid again")

        fresh = self.cmd_seen and (now - self.cmd_time) <= self.cmd_timeout_s
        if not safe or not fresh or not self._feedback_fresh_ok(now):
            if self.cmd_seen and not fresh and not self._timeout_logged:
                self._timeout_logged = True
                self.get_logger().warning(
                    f"/cmd_vel timed out after {self.cmd_timeout_s:.2f}s: commanding zero wheel speed immediately"
                )
            self.ramp.reset()
            self._publish_command(now, [0.0] * 6, [0] * 6, 0)
            return

        v, w = self.ramp.step(self.cmd_v, self.cmd_w, dt)
        if v == 0.0 and w == 0.0:
            self._publish_command(now, [0.0] * 6, [0] * 6, 0)
            return
        target_rpm, duty, enable_mask = self.kinematics.motor_targets(v, w)
        self._publish_command(now, target_rpm, duty, enable_mask)

    def _publish_command(self, now: float, target_rpm, duty, enable_mask: int) -> None:
        msg = WheelCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.sequence = self.command_sequence
        self.command_sequence += 1
        msg.target_rpm = [float(v) for v in target_rpm]
        msg.duty_permille = [int(v) for v in duty]
        msg.enable_mask = int(enable_mask) & 0x3F
        self.command_pub.publish(msg)

    # ------------------------------------------------------------------ odometry
    def _publish_odometry(self) -> None:
        now = time.monotonic()
        if self._last_valid_feedback_time is None or self._last_twist is None:
            return
        if now - self._last_valid_feedback_time > self.feedback_timeout_s:
            if not self._odom_stale_logged:
                self._odom_stale_logged = True
                self.get_logger().warning("Encoder feedback is stale: wheel odometry publication paused")
            return

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = float(self.odom_x)
        msg.pose.pose.position.y = float(self.odom_y)
        msg.pose.pose.orientation.z = math.sin(self.odom_yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.odom_yaw / 2.0)
        pose_cov = [0.0] * 36
        pose_cov[0] = float(self.get_parameter("odom_pose_cov_xy").value)
        pose_cov[7] = float(self.get_parameter("odom_pose_cov_xy").value)
        pose_cov[14] = 1.0e3   # z is not observed by wheel odometry
        pose_cov[21] = 1.0e3   # roll
        pose_cov[28] = 1.0e3   # pitch
        pose_cov[35] = float(self.get_parameter("odom_pose_cov_yaw").value)
        msg.pose.covariance = pose_cov
        msg.twist.twist.linear.x = float(self._last_twist[0])
        msg.twist.twist.angular.z = float(self._last_twist[1])
        twist_cov = [0.0] * 36
        twist_cov[0] = float(self.get_parameter("odom_twist_cov_v").value)
        twist_cov[7] = 1.0e3   # lateral velocity not observed
        twist_cov[14] = 1.0e3
        twist_cov[21] = 1.0e3
        twist_cov[28] = 1.0e3
        twist_cov[35] = float(self.get_parameter("odom_twist_cov_w").value)
        msg.twist.covariance = twist_cov
        self.odometry_pub.publish(msg)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = MotorControllerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"motor_controller terminated: {exc}")
        else:
            print(f"motor_controller failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
