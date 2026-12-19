"""Rover state aggregator, odom->base_link TF broadcaster and optional battery monitor."""

from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    BatteryStatus,
    EmergencyStop,
    MotorStatus,
    RoverStatus,
    SafetyState,
    SciencePumpStatus,
    ScienceServoStatus,
    WheelFeedback,
)

from .battery import BatteryReading, read_sysfs_battery
from .status import derive_rover_state


class RobotStateNode(Node):
    def __init__(self) -> None:
        super().__init__("robot_state")
        self.status_rate_hz = float(self.declare_parameter("status_rate_hz", 5.0).value)
        self.tf_rate_hz = float(self.declare_parameter("tf_rate_hz", 20.0).value)
        self.publish_identity_odom_tf = bool(self.declare_parameter("publish_identity_odom_tf", True).value)
        self.odom_timeout_s = float(self.declare_parameter("odom_timeout_s", 1.0).value)
        self.motors_timeout_s = float(self.declare_parameter("motors_timeout_s", 0.6).value)
        self.science_timeout_s = float(self.declare_parameter("science_timeout_s", 1.5).value)
        self.safety_timeout_s = float(self.declare_parameter("safety_timeout_s", 0.6).value)
        self.cmd_vel_timeout_s = float(self.declare_parameter("cmd_vel_timeout_s", 0.3).value)
        self.battery_stale_s = float(self.declare_parameter("battery_stale_s", 3.0).value)
        self.odom_frame = str(self.declare_parameter("odom_frame_id", "odom").value)
        self.base_frame = str(self.declare_parameter("base_frame_id", "base_link").value)
        self.battery_enabled = bool(self.declare_parameter("battery_enabled", False).value)
        self.battery_source = str(self.declare_parameter("battery_source", "sysfs").value)
        self.battery_sysfs_path = str(
            self.declare_parameter("battery_sysfs_path", "/sys/class/power_supply/BAT0").value
        )
        self.battery_rate_hz = float(self.declare_parameter("battery_rate_hz", 1.0).value)
        self.battery_charging_values = list(
            self.declare_parameter("battery_charging_status_values", ["Charging", "Full"]).value
        )
        for name, value in (
            ("status_rate_hz", self.status_rate_hz),
            ("tf_rate_hz", self.tf_rate_hz),
            ("odom_timeout_s", self.odom_timeout_s),
            ("motors_timeout_s", self.motors_timeout_s),
            ("science_timeout_s", self.science_timeout_s),
            ("safety_timeout_s", self.safety_timeout_s),
            ("cmd_vel_timeout_s", self.cmd_vel_timeout_s),
        ):
            if value <= 0.0 or not math.isfinite(value):
                raise RuntimeError(f"{name} must be a finite value > 0")
        if self.battery_enabled:
            if self.battery_source != "sysfs":
                raise RuntimeError(f"Unsupported battery_source '{self.battery_source}' (supported: sysfs)")
            if self.battery_rate_hz <= 0.0:
                raise RuntimeError("battery_rate_hz must be > 0")

        self.status_pub = self.create_publisher(RoverStatus, "/rover/status", qos_profile("telemetry"))
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, "/wheel/odometry", self._on_odom, qos_profile("telemetry"))
        self.create_subscription(MotorStatus, "/motor/status", self._on_motor_status, qos_profile("telemetry"))
        self.create_subscription(WheelFeedback, "/wheel/feedback", self._on_feedback, qos_profile("telemetry"))
        self.create_subscription(
            ScienceServoStatus, "/science/servo_status", self._on_servo_status, qos_profile("telemetry")
        )
        self.create_subscription(
            SciencePumpStatus, "/science/pump_status", self._on_pump_status, qos_profile("telemetry")
        )
        self.create_subscription(SafetyState, "/rover/safety_state", self._on_safety, qos_profile("state_latched"))
        self.create_subscription(
            EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched")
        )
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, qos_profile("command_latest"))
        self.create_subscription(BatteryStatus, "/battery/status", self._on_battery, qos_profile("telemetry"))

        self.odom: Optional[Odometry] = None
        self.odom_time: Optional[float] = None
        self.motor_status: Optional[MotorStatus] = None
        self.motor_status_time: Optional[float] = None
        self.feedback: Optional[WheelFeedback] = None
        self.feedback_time: Optional[float] = None
        self.servo_status: Optional[ScienceServoStatus] = None
        self.servo_status_time: Optional[float] = None
        self.pump_status: Optional[SciencePumpStatus] = None
        self.pump_status_time: Optional[float] = None
        self.safety: Optional[SafetyState] = None
        self.safety_time: Optional[float] = None
        self.estop: Optional[EmergencyStop] = None
        self.estop_time: Optional[float] = None
        self.cmd_vel: Optional[Twist] = None
        self.cmd_vel_time: Optional[float] = None
        self.battery_reading: Optional[BatteryReading] = None
        self.battery_time: Optional[float] = None
        self._identity_tf_logged = False
        self._last_no_odom_log = 0.0

        self.battery_pub = None
        if self.battery_enabled:
            self.battery_pub = self.create_publisher(BatteryStatus, "/battery/status", qos_profile("telemetry"))
            self.create_timer(1.0 / self.battery_rate_hz, self._on_battery_timer)
            self.get_logger().info(
                f"Battery monitor enabled: source=sysfs path={self.battery_sysfs_path}"
            )
        else:
            self.get_logger().info(
                "Battery monitor disabled (battery_enabled=false): /battery/status is not published by this node"
            )

        self.create_timer(1.0 / self.status_rate_hz, self._publish_status)
        self.create_timer(1.0 / self.tf_rate_hz, self._publish_tf)

    # ------------------------------------------------------------------ callbacks
    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        self.odom_time = time.monotonic()

    def _on_motor_status(self, msg: MotorStatus) -> None:
        self.motor_status = msg
        self.motor_status_time = time.monotonic()

    def _on_feedback(self, msg: WheelFeedback) -> None:
        self.feedback = msg
        self.feedback_time = time.monotonic()

    def _on_servo_status(self, msg: ScienceServoStatus) -> None:
        self.servo_status = msg
        self.servo_status_time = time.monotonic()

    def _on_pump_status(self, msg: SciencePumpStatus) -> None:
        self.pump_status = msg
        self.pump_status_time = time.monotonic()

    def _on_safety(self, msg: SafetyState) -> None:
        self.safety = msg
        self.safety_time = time.monotonic()

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg
        self.estop_time = time.monotonic()

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel = msg
        self.cmd_vel_time = time.monotonic()

    def _on_battery(self, msg: BatteryStatus) -> None:
        self.battery_reading = BatteryReading(
            valid=bool(msg.valid),
            voltage_v=float(msg.voltage_v),
            current_a=float(msg.current_a),
            percentage=float(msg.percentage),
            charging=bool(msg.charging),
        )
        self.battery_time = time.monotonic()

    def _on_battery_timer(self) -> None:
        if self.battery_source != "sysfs" or self.battery_pub is None:
            return
        reading = read_sysfs_battery(self.battery_sysfs_path, self.battery_charging_values)
        self.battery_reading = reading
        self.battery_time = time.monotonic()
        msg = BatteryStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.valid = bool(reading.valid)
        msg.voltage_v = float(reading.voltage_v) if reading.valid else 0.0
        msg.current_a = float(reading.current_a) if reading.valid else 0.0
        msg.percentage = float(reading.percentage) if reading.valid else -1.0
        msg.charging = bool(reading.charging)
        msg.source = "sysfs"
        self.battery_pub.publish(msg)
        if not reading.valid:
            now = time.monotonic()
            if now - self._last_no_odom_log > 30.0:
                self._last_no_odom_log = now
                self.get_logger().warning(f"Battery monitor cannot read {self.battery_sysfs_path}: {reading.error}")

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _fresh(t: Optional[float], timeout: float, now: float) -> bool:
        return t is not None and (now - t) <= timeout

    # ------------------------------------------------------------------ TF
    def _publish_tf(self) -> None:
        now_mono = time.monotonic()
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        if self.odom is not None and self._fresh(self.odom_time, self.odom_timeout_s, now_mono):
            p = self.odom.pose.pose.position
            q = self.odom.pose.pose.orientation
            transform.transform.translation.x = float(p.x)
            transform.transform.translation.y = float(p.y)
            transform.transform.translation.z = 0.0
            transform.transform.rotation.x = 0.0
            transform.transform.rotation.y = 0.0
            transform.transform.rotation.z = float(q.z)
            transform.transform.rotation.w = float(q.w)
            self.tf_broadcaster.sendTransform(transform)
            return
        if self.publish_identity_odom_tf:
            transform.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(transform)
            if not self._identity_tf_logged:
                self._identity_tf_logged = True
                self.get_logger().warning(
                    "No fresh /wheel/odometry yet (valid encoders required): publishing identity "
                    "odom->base_link so TF consumers can start. This is not encoder odometry."
                )

    # ------------------------------------------------------------------ status
    def _publish_status(self) -> None:
        now = time.monotonic()
        safety_fresh = self._fresh(self.safety_time, self.safety_timeout_s, now)
        estop_fresh = self._fresh(self.estop_time, self.safety_timeout_s, now)
        motor_fresh = self._fresh(self.motor_status_time, self.motors_timeout_s, now)
        feedback_fresh = self._fresh(self.feedback_time, self.motors_timeout_s, now)
        servo_fresh = self._fresh(self.servo_status_time, self.science_timeout_s, now)
        pump_fresh = self._fresh(self.pump_status_time, self.science_timeout_s, now)
        cmd_fresh = self._fresh(self.cmd_vel_time, self.cmd_vel_timeout_s, now)
        battery_fresh = self._fresh(self.battery_time, self.battery_stale_s, now)
        safety = self.safety if safety_fresh else None
        estop = self.estop if estop_fresh else None

        estop_latched = bool((estop.latched if estop else False) or (safety.estop_latched if safety else False))
        estop_active = bool((estop.active if estop else False) or (safety.estop_active if safety else False))
        estop_reason = ""
        if estop is not None and estop.reason:
            estop_reason = estop.reason
        elif safety is not None and safety.estop_reason:
            estop_reason = safety.estop_reason

        cmd_v = float(self.cmd_vel.linear.x) if (cmd_fresh and self.cmd_vel is not None) else 0.0
        cmd_w = float(self.cmd_vel.angular.z) if (cmd_fresh and self.cmd_vel is not None) else 0.0
        wheel_rpm = list(self.feedback.measured_rpm) if (feedback_fresh and self.feedback is not None) else [0.0] * 6
        driving = abs(cmd_v) > 0.01 or abs(cmd_w) > 0.02 or any(abs(v) > 1.0 for v in wheel_rpm)

        msg = RoverStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.state = derive_rover_state(
            safety_known=safety is not None,
            estop_latched=estop_latched,
            estop_active=estop_active,
            hardware_ok=bool(safety.hardware_ok) if safety else False,
            base_link_ok=bool(safety.base_link_ok) if safety else False,
            motion_allowed=bool(safety.motion_allowed) if safety else False,
            driving=driving,
        )
        msg.base_link_ok = bool(safety.base_link_ok) if safety else False
        msg.teensy_link_ok = bool(safety.teensy_link_ok) if safety else False
        msg.esp32_link_ok = bool(safety.esp32_link_ok) if safety else False
        msg.estop_active = estop_active
        msg.estop_latched = estop_latched
        msg.motion_allowed = bool(safety.motion_allowed) if safety else False
        msg.estop_reason = estop_reason
        if motor_fresh and self.motor_status is not None:
            msg.motors_enabled = bool(self.motor_status.enabled_mask)
            msg.motor_state = int(self.motor_status.state)
            msg.motor_state_name = str(self.motor_status.state_name)
            msg.motor_fault_mask = int(self.motor_status.fault_mask)
        else:
            msg.motors_enabled = False
            msg.motor_state = MotorStatus.STATE_OFFLINE
            msg.motor_state_name = "OFFLINE" if self.motor_status is None else "STALE"
            msg.motor_fault_mask = 0
        msg.pump_on_mask = int(self.pump_status.on_mask) if (pump_fresh and self.pump_status) else 0
        msg.pump_fault_mask = int(self.pump_status.fault_mask) if (pump_fresh and self.pump_status) else 0
        msg.wheel_rpm = [float(v) for v in wheel_rpm]
        msg.servo_angle_deg = (
            [float(v) for v in self.servo_status.position_deg] if (servo_fresh and self.servo_status) else [0.0, 0.0, 0.0]
        )
        msg.cmd_linear_mps = cmd_v
        msg.cmd_angular_radps = cmd_w
        if battery_fresh and self.battery_reading is not None and self.battery_reading.valid:
            msg.battery_valid = True
            msg.battery_voltage = float(self.battery_reading.voltage_v)
            msg.battery_percent = float(self.battery_reading.percentage)
        else:
            msg.battery_valid = False
            msg.battery_voltage = 0.0
            msg.battery_percent = 0.0
        self.status_pub.publish(msg)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = RobotStateNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"robot_state terminated: {exc}")
        else:
            print(f"robot_state failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
