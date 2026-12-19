"""Independent onboard safety manager for the VISHWA rover."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    EmergencyStop,
    EmergencyStopRequest,
    Heartbeat,
    MotorStatus,
    SafetyState,
    SciencePumpStatus,
    ScienceServoStatus,
    WheelCommand,
    WheelFeedback,
)
from vishwa_interfaces.srv import ResetEmergencyStop

from .safety_core import SafetyConfig, SafetyCore


class SafetyManagerNode(Node):
    def __init__(self) -> None:
        super().__init__("safety_manager")

        cfg = SafetyConfig(
            base_heartbeat_timeout_s=float(self.declare_parameter("base_heartbeat_timeout_s", 0.6).value),
            cmd_vel_timeout_s=float(self.declare_parameter("cmd_vel_timeout_s", 0.3).value),
            teensy_status_timeout_s=float(self.declare_parameter("teensy_status_timeout_s", 0.6).value),
            teensy_feedback_timeout_s=float(self.declare_parameter("teensy_feedback_timeout_s", 0.6).value),
            esp32_status_timeout_s=float(self.declare_parameter("esp32_status_timeout_s", 1.0).value),
            motor_controller_timeout_s=float(self.declare_parameter("motor_controller_timeout_s", 0.5).value),
            require_base_heartbeat=bool(self.declare_parameter("require_base_heartbeat", True).value),
            require_esp32=bool(self.declare_parameter("require_esp32", True).value),
            firmware_reset_grace_s=float(self.declare_parameter("firmware_reset_grace_s", 1.0).value),
        )
        try:
            self.core = SafetyCore(cfg)
        except ValueError as exc:
            raise RuntimeError(f"Invalid safety_manager configuration: {exc}") from exc

        self.publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 10.0).value)
        self.heartbeat_rate_hz = float(self.declare_parameter("heartbeat_publish_rate_hz", 2.0).value)
        self.estop_period_s = float(self.declare_parameter("emergency_stop_publish_period_s", 0.5).value)
        for name, value in (
            ("publish_rate_hz", self.publish_rate_hz),
            ("heartbeat_publish_rate_hz", self.heartbeat_rate_hz),
            ("emergency_stop_publish_period_s", self.estop_period_s),
        ):
            if value <= 0.0:
                raise RuntimeError(f"{name} must be > 0")

        self.state_pub = self.create_publisher(
            SafetyState, "/rover/safety_state", qos_profile("state_latched")
        )
        self.estop_pub = self.create_publisher(
            EmergencyStop, "/rover/emergency_stop", qos_profile("state_latched")
        )
        self.heartbeat_pub = self.create_publisher(
            Heartbeat, "/rover/heartbeat", qos_profile("heartbeat")
        )

        self.create_subscription(Heartbeat, "/base/heartbeat", self._on_base_heartbeat, qos_profile("heartbeat"))
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, qos_profile("command_latest"))
        self.create_subscription(
            WheelCommand, "/wheel/commands", self._on_wheel_command, qos_profile("command_latest")
        )
        self.create_subscription(
            WheelFeedback, "/wheel/feedback", self._on_feedback, qos_profile("telemetry")
        )
        self.create_subscription(MotorStatus, "/motor/status", self._on_motor_status, qos_profile("telemetry"))
        self.create_subscription(
            SciencePumpStatus, "/science/pump_status", self._on_pump_status, qos_profile("telemetry")
        )
        self.create_subscription(
            ScienceServoStatus, "/science/servo_status", self._on_servo_status, qos_profile("telemetry")
        )
        self.create_subscription(
            EmergencyStopRequest,
            "/safety/emergency_stop_request",
            self._on_estop_request,
            qos_profile("command_burst"),
        )
        self.create_service(ResetEmergencyStop, "/rover/reset_emergency_stop", self._on_reset_estop)

        self.sequence = 0
        self.heartbeat_sequence = 0
        self._last_estop_publish = 0.0
        self._last_heartbeat_publish = 0.0
        self._last_latched: Optional[bool] = None
        self._last_snapshot: dict = {}
        self._last_logged_reason = ""

        self.create_timer(1.0 / self.publish_rate_hz, self._tick)
        self.get_logger().info(
            "Safety manager started (latched E-stop state is published on /rover/emergency_stop; "
            "reset requires /rover/reset_emergency_stop with confirm=true)"
        )

    # ------------------------------------------------------------------ inputs
    def _on_base_heartbeat(self, _msg: Heartbeat) -> None:
        self.core.note_base_heartbeat(time.monotonic())

    def _on_cmd_vel(self, _msg: Twist) -> None:
        self.core.note_cmd_vel(time.monotonic())

    def _on_wheel_command(self, _msg: WheelCommand) -> None:
        self.core.note_motor_controller(time.monotonic())

    def _on_feedback(self, _msg: WheelFeedback) -> None:
        self.core.note_teensy_feedback(time.monotonic())

    def _on_motor_status(self, msg: MotorStatus) -> None:
        if msg.state in (MotorStatus.STATE_OFFLINE, MotorStatus.STATE_CONNECTING):
            # Synthetic bridge state: do not treat it as a fresh Teensy frame.
            return
        self.core.note_teensy_status(time.monotonic(), int(msg.state), int(msg.fault_mask))

    def _on_pump_status(self, msg: SciencePumpStatus) -> None:
        self.core.note_esp32_status(
            time.monotonic(), bool(msg.estop_latched), bool(msg.watchdog_latched)
        )

    def _on_servo_status(self, _msg: ScienceServoStatus) -> None:
        # Either status stream proves the ESP32 link is alive. Latched flags
        # come from PUMP_STATUS, which firmware transmits with SERVO_STATUS.
        self.core.note_esp32_alive(time.monotonic())

    def _on_estop_request(self, msg: EmergencyStopRequest) -> None:
        if not msg.engage:
            self.get_logger().warning(
                "Ignored EmergencyStopRequest with engage=false: remote release is not permitted"
            )
            return
        now = time.monotonic()
        self.core.request_estop(str(msg.source), str(msg.reason), now)
        self.get_logger().error(
            f"EMERGENCY STOP requested by '{msg.source}': {msg.reason}"
        )
        self._publish_now(now, force_estop=True)

    # ------------------------------------------------------------------ output
    def _publish_now(self, now: float, force_estop: bool = False) -> None:
        snap = self.core.update(now)
        self._last_snapshot = snap
        self._publish_safety_state(snap)
        latched = bool(snap["estop_latched"])
        changed = self._last_latched is None or latched != self._last_latched
        if force_estop or changed or (now - self._last_estop_publish) >= self.estop_period_s:
            self._publish_estop(snap)
            self._last_estop_publish = now
        if changed:
            if latched:
                self.get_logger().error(f"E-STOP LATCHED: {snap['estop_source']}: {snap['estop_reason']}")
            elif self._last_latched is not None:
                self.get_logger().warning("E-stop latch cleared; waiting for healthy hardware and fresh commands")
            else:
                self.get_logger().info(
                    "Safety manager initialised with no latched E-stop; motion remains gated until links and "
                    "base heartbeat are healthy"
                )
            self._last_latched = latched

    def _tick(self) -> None:
        now = time.monotonic()
        self._publish_now(now)
        if (now - self._last_heartbeat_publish) >= (1.0 / self.heartbeat_rate_hz):
            self._last_heartbeat_publish = now
            msg = Heartbeat()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "rover"
            msg.source = "rover_safety"
            msg.sequence = self.heartbeat_sequence
            self.heartbeat_sequence += 1
            snap = self._last_snapshot
            msg.state = Heartbeat.RUNNING if snap.get("motion_allowed", False) else Heartbeat.DEGRADED
            self.heartbeat_pub.publish(msg)

    def _publish_estop(self, snap: dict) -> None:
        msg = EmergencyStop()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "rover"
        msg.active = bool(snap["estop_active"])
        msg.latched = bool(snap["estop_latched"])
        msg.source = str(snap["estop_source"])
        msg.reason = str(snap["estop_reason"])
        msg.sequence = self.sequence
        self.sequence += 1
        self.estop_pub.publish(msg)

    def _publish_safety_state(self, snap: dict) -> None:
        msg = SafetyState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "rover"
        msg.estop_active = bool(snap["estop_active"])
        msg.estop_latched = bool(snap["estop_latched"])
        msg.estop_source = str(snap["estop_source"])
        msg.estop_reason = str(snap["estop_reason"])
        msg.base_link_ok = bool(snap["base_link_ok"])
        msg.heartbeat_fresh = bool(snap["heartbeat_fresh"])
        msg.cmd_vel_fresh = bool(snap["cmd_vel_fresh"])
        msg.teensy_link_ok = bool(snap["teensy_link_ok"])
        msg.esp32_link_ok = bool(snap["esp32_link_ok"])
        msg.motor_controller_ok = bool(snap["motor_controller_ok"])
        msg.hardware_ok = bool(snap["hardware_ok"])
        msg.motion_allowed = bool(snap["motion_allowed"])
        msg.sequence = self.sequence
        self.sequence += 1
        self.state_pub.publish(msg)

    # ------------------------------------------------------------------ reset service
    def _on_reset_estop(self, request: ResetEmergencyStop.Request, response: ResetEmergencyStop.Response) -> ResetEmergencyStop.Response:
        if not bool(request.confirm):
            response.success = False
            response.message = "Explicit confirmation required: confirm=true was not set."
            return response
        now = time.monotonic()
        success, message = self.core.reset(now)
        response.success = bool(success)
        response.message = message
        if success:
            self.get_logger().warning(
                f"Emergency-stop latch reset by '{request.requested_by}': {message}"
            )
            self._publish_now(now, force_estop=True)
        else:
            self.get_logger().warning(
                f"Emergency-stop reset REFUSED for '{request.requested_by}': {message}"
            )
        return response


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = SafetyManagerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"safety_manager terminated: {exc}")
        else:
            print(f"safety_manager failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
