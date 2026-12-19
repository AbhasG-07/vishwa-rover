"""Science-module command validation, safety gating and safe-state reset service."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    EmergencyStop,
    SafetyState,
    SciencePumpCommand,
    SciencePumpStatus,
    ScienceServoCommand,
    ScienceServoStatus,
)
from vishwa_interfaces.srv import ResetScience

from .validation import (
    PUMP_ACTION_ALL_OFF,
    PUMP_ACTION_OFF,
    PUMP_ACTION_ON,
    SERVO_DIRECT_ANGLE,
    SERVO_SAFE,
    ScienceConfig,
    ScienceConfigError,
    pump_bit,
    validate_pump_command,
    validate_servo_command,
)


class ScienceControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("science_controller")
        cfg = ScienceConfig.from_params(
            {
                "servo_min_deg": self.declare_parameter("servo_min_deg", [10.0, 10.0, 10.0]).value,
                "servo_max_deg": self.declare_parameter("servo_max_deg", [170.0, 170.0, 170.0]).value,
            }
        )
        try:
            cfg.validate()
        except ScienceConfigError as exc:
            raise RuntimeError(f"Invalid science_controller configuration: {exc}") from exc
        self.config = cfg
        self.status_timeout_s = float(self.declare_parameter("status_timeout_s", 1.5).value)
        self.safety_timeout_s = float(self.declare_parameter("safety_timeout_s", 1.0).value)
        self.require_safety_state = bool(self.declare_parameter("require_safety_state", True).value)
        if self.status_timeout_s <= 0.0 or self.safety_timeout_s <= 0.0:
            raise RuntimeError("status_timeout_s and safety_timeout_s must be > 0")

        self.servo_resolved_pub = self.create_publisher(
            ScienceServoCommand, "/science/servo_command_resolved", qos_profile("command_burst")
        )
        self.pump_resolved_pub = self.create_publisher(
            SciencePumpCommand, "/science/pump_command_resolved", qos_profile("command_burst")
        )
        self.create_subscription(
            ScienceServoCommand, "/science/servo_command", self._on_servo_command, qos_profile("command_burst")
        )
        self.create_subscription(
            SciencePumpCommand, "/science/pump_command", self._on_pump_command, qos_profile("command_burst")
        )
        self.create_subscription(
            SciencePumpStatus, "/science/pump_status", self._on_pump_status, qos_profile("telemetry")
        )
        self.create_subscription(
            ScienceServoStatus, "/science/servo_status", self._on_servo_status, qos_profile("telemetry")
        )
        self.create_subscription(
            SafetyState, "/rover/safety_state", self._on_safety_state, qos_profile("state_latched")
        )
        self.create_subscription(
            EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched")
        )
        self.create_service(ResetScience, "/science/reset_safe_state", self._on_reset_science)

        self.pump_on_mask = 0
        self.pump_configured_mask = 0
        self.pump_state_time: Optional[float] = None
        self.servo_state_time: Optional[float] = None
        self.safety_state: Optional[SafetyState] = None
        self.safety_time: Optional[float] = None
        self.estop: Optional[EmergencyStop] = None
        self.estop_time: Optional[float] = None
        self.out_sequence = 0
        self._last_gate_log: dict = {}

    # ------------------------------------------------------------------ state cache
    def _on_pump_status(self, msg: SciencePumpStatus) -> None:
        self.pump_on_mask = int(msg.on_mask) & 0x1F
        self.pump_configured_mask = int(msg.configured_mask) & 0x1F
        self.pump_state_time = time.monotonic()

    def _on_servo_status(self, msg: ScienceServoStatus) -> None:
        self.servo_state_time = time.monotonic()

    def _on_safety_state(self, msg: SafetyState) -> None:
        self.safety_state = msg
        self.safety_time = time.monotonic()

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg
        self.estop_time = time.monotonic()

    def _throttled(self, key: str, message: str, period: float = 2.0) -> None:
        now = time.monotonic()
        if now - self._last_gate_log.get(key, -1e9) >= period:
            self._last_gate_log[key] = now
            self.get_logger().warning(message)

    def _commands_allowed(self) -> tuple:
        if not self.require_safety_state:
            return True, ""
        now = time.monotonic()
        if self.safety_state is None or self.safety_time is None or self.estop is None or self.estop_time is None:
            return False, "waiting for /rover/safety_state and /rover/emergency_stop"
        if now - self.safety_time > self.safety_timeout_s or now - self.estop_time > self.safety_timeout_s:
            return False, "safety state is stale"
        if self.estop.latched or self.estop.active or self.safety_state.estop_latched:
            return False, "emergency stop is latched/active"
        if not self.safety_state.motion_allowed:
            return False, "rover safety manager has not cleared science/rover motion"
        return True, ""

    def _pump_status_fresh(self) -> bool:
        return self.pump_state_time is not None and (time.monotonic() - self.pump_state_time) <= self.status_timeout_s

    # ------------------------------------------------------------------ command paths
    def _on_servo_command(self, msg: ScienceServoCommand) -> None:
        reason = validate_servo_command(int(msg.servo_id), int(msg.command), float(msg.angle_deg), self.config)
        if reason is not None:
            self._throttled("servo_invalid", f"Rejected servo command: {reason}")
            return
        allowed, gate_reason = self._commands_allowed()
        if not allowed:
            self._throttled("servo_gate", f"Dropped servo command: {gate_reason}")
            return
        out = ScienceServoCommand()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "science"
        out.sequence = self.out_sequence
        self.out_sequence += 1
        out.servo_id = int(msg.servo_id)
        out.command = int(msg.command)
        out.angle_deg = float(msg.angle_deg) if msg.command == SERVO_DIRECT_ANGLE else 0.0
        self.servo_resolved_pub.publish(out)

    def _on_pump_command(self, msg: SciencePumpCommand) -> None:
        reason = validate_pump_command(int(msg.pump_id), int(msg.action))
        if reason is not None:
            self._throttled("pump_invalid", f"Rejected pump command: {reason}")
            return
        allowed, gate_reason = self._commands_allowed()
        if not allowed:
            self._throttled("pump_gate", f"Dropped pump command: {gate_reason}")
            return
        if msg.action == PUMP_ACTION_ON:
            if not self._pump_status_fresh():
                self._throttled("pump_stale", "Rejected pump ON: ESP32 pump feedback is not fresh")
                return
            if not (self.pump_configured_mask & pump_bit(int(msg.pump_id))):
                self._throttled(
                    "pump_unconfigured", f"Rejected pump ON {msg.pump_id}: channel is not configured on ESP32"
                )
                return
        if msg.action == PUMP_ACTION_OFF and self.pump_state_time is not None:
            if not (self.pump_configured_mask & pump_bit(int(msg.pump_id))):
                self._throttled("pump_unconfigured", f"Rejected pump OFF {msg.pump_id}: channel is not configured")
                return
        self._publish_pump(int(msg.pump_id), int(msg.action))

    def _publish_pump(self, pump_id: int, action: int) -> None:
        out = SciencePumpCommand()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "science"
        out.sequence = self.out_sequence
        self.out_sequence += 1
        out.pump_id = int(pump_id)
        out.action = int(action)
        self.pump_resolved_pub.publish(out)

    def _publish_servo(self, servo_id: int, command: int, angle_deg: float = 0.0) -> None:
        out = ScienceServoCommand()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "science"
        out.sequence = self.out_sequence
        self.out_sequence += 1
        out.servo_id = int(servo_id)
        out.command = int(command)
        out.angle_deg = float(angle_deg)
        self.servo_resolved_pub.publish(out)

    # ------------------------------------------------------------------ reset service
    def _on_reset_science(self, request: ResetScience.Request, response: ResetScience.Response) -> ResetScience.Response:
        if not bool(request.confirm):
            response.success = False
            response.message = "Confirmation required: call with confirm=true after verifying the area is safe."
            return response
        allowed, gate_reason = self._commands_allowed()
        if not allowed:
            response.success = False
            response.message = (
                f"Science safe-state reset refused: {gate_reason}. "
                "If the emergency stop is latched, use /rover/reset_emergency_stop first."
            )
            return response
        if not self._pump_status_fresh():
            response.success = False
            response.message = "Science safe-state reset refused: ESP32 status is not fresh (link down?)."
            return response
        # Safe commands only: every pump OFF and every servo to its configured
        # safe angle. No previously active pump state is restored.
        self._publish_pump(0, PUMP_ACTION_ALL_OFF)
        self._publish_servo(0, SERVO_SAFE, 0.0)
        response.success = True
        response.message = (
            "Sent ALL_PUMPS_OFF and servo SAFE commands. "
            "Servos move to safe angles at their configured slew rate; pumps remain OFF."
        )
        self.get_logger().warning(
            f"Science safe-state reset by '{request.requested_by}': ALL_PUMPS_OFF + servo SAFE sent"
        )
        return response


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = ScienceControllerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"science_controller terminated: {exc}")
        else:
            print(f"science_controller failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
