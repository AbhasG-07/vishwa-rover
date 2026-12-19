"""ROS 2 keyboard teleoperation node for the VISHWA base station."""

from __future__ import annotations

import math
import os
import signal
import sys
import time
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    EmergencyStop,
    EmergencyStopRequest,
    Heartbeat,
    RoverStatus,
    SciencePumpCommand,
    SciencePumpStatus,
    ScienceServoCommand,
)
from vishwa_interfaces.srv import ResetScience

from .backends import BackendError, TtyUI, create_backend
from .core import TeleopAction, TeleopConfig, TeleopCore

_PUMP_ALL_OFF = 2  # SciencePumpCommand.ACTION_ALL_OFF


class TeleopNode(Node):
    def __init__(self) -> None:
        super().__init__("teleop_node")
        self.backend_mode = str(self.declare_parameter("backend", "auto").value).lower()
        self.command_rate_hz = float(self.declare_parameter("command_rate_hz", 20.0).value)
        self.heartbeat_rate_hz = float(self.declare_parameter("heartbeat_rate_hz", 10.0).value)
        self.ui_rate_hz = float(self.declare_parameter("ui_rate_hz", 10.0).value)
        self.estop_message_timeout_s = float(self.declare_parameter("estop_message_timeout_s", 1.2).value)
        self.pump_feedback_timeout_s = float(self.declare_parameter("pump_feedback_timeout_s", 1.0).value)
        self.rover_status_timeout_s = float(self.declare_parameter("rover_status_timeout_s", 0.8).value)
        for name, value in (
            ("command_rate_hz", self.command_rate_hz),
            ("heartbeat_rate_hz", self.heartbeat_rate_hz),
            ("ui_rate_hz", self.ui_rate_hz),
            ("estop_message_timeout_s", self.estop_message_timeout_s),
            ("pump_feedback_timeout_s", self.pump_feedback_timeout_s),
            ("rover_status_timeout_s", self.rover_status_timeout_s),
        ):
            if value <= 0.0 or not math.isfinite(value):
                raise RuntimeError(f"{name} must be a finite value > 0")

        def tuple_param(name: str, default: List[str]) -> tuple:
            value = self.declare_parameter(name, default).value
            if isinstance(value, str):
                value = [value]
            return tuple(str(v) for v in value)

        try:
            self.cfg = TeleopConfig(
                normal_linear_speed_mps=float(self.declare_parameter("normal_linear_speed_mps", 0.45).value),
                normal_angular_speed_radps=float(self.declare_parameter("normal_angular_speed_radps", 0.70).value),
                slow_linear_speed_mps=float(self.declare_parameter("slow_linear_speed_mps", 0.18).value),
                slow_angular_speed_radps=float(self.declare_parameter("slow_angular_speed_radps", 0.30).value),
                rotate_angular_speed_radps=float(self.declare_parameter("rotate_angular_speed_radps", 0.70).value),
                slow_rotate_angular_speed_radps=float(
                    self.declare_parameter("slow_rotate_angular_speed_radps", 0.30).value
                ),
                pump_startup_grace_s=float(self.declare_parameter("pump_startup_grace_s", 1.5).value),
                deadman_timeout_s=float(self.declare_parameter("deadman_timeout_s", 0.30).value),
                terminal_pulse_s=float(self.declare_parameter("terminal_pulse_s", 0.45).value),
                terminal_stop_override_s=float(self.declare_parameter("terminal_stop_override_s", 0.8).value),
                terminal_repeat_guard_s=float(self.declare_parameter("terminal_repeat_guard_s", 0.8).value),
                reset_confirm_window_s=float(self.declare_parameter("reset_confirm_window_s", 3.0).value),
                keymap_forward=tuple_param("keymap_forward", ["w"]),
                keymap_reverse=tuple_param("keymap_reverse", ["s"]),
                keymap_turn_left=tuple_param("keymap_turn_left", ["a"]),
                keymap_turn_right=tuple_param("keymap_turn_right", ["d"]),
                keymap_rotate_ccw=tuple_param("keymap_rotate_ccw", ["q"]),
                keymap_rotate_cw=tuple_param("keymap_rotate_cw", ["e"]),
                keymap_stop=tuple_param("keymap_stop", ["space"]),
                keymap_exit=tuple_param("keymap_exit", ["escape"]),
                keymap_pump_toggle=tuple_param("keymap_pump_toggle", ["z", "x", "c", "v", "b"]),
                keymap_all_pumps_off=tuple_param("keymap_all_pumps_off", ["f"]),
                keymap_servo_presets=tuple_param(
                    "keymap_servo_presets", ["1", "2", "3", "4", "5", "6", "7", "8", "9"]
                ),
                keymap_reset_science=tuple_param("keymap_reset_science", ["r"]),
            )
            self.cfg.validate()
        except (ValueError, TypeError) as exc:
            raise RuntimeError(f"Invalid teleop configuration: {exc}") from exc

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", qos_profile("command_latest"))
        self.heartbeat_pub = self.create_publisher(Heartbeat, "/base/heartbeat", qos_profile("heartbeat"))
        self.estop_request_pub = self.create_publisher(
            EmergencyStopRequest, "/safety/emergency_stop_request", qos_profile("command_burst")
        )
        self.servo_pub = self.create_publisher(
            ScienceServoCommand, "/science/servo_command", qos_profile("command_burst")
        )
        self.pump_pub = self.create_publisher(
            SciencePumpCommand, "/science/pump_command", qos_profile("command_burst")
        )
        self.create_subscription(RoverStatus, "/rover/status", self._on_rover_status, qos_profile("telemetry"))
        self.create_subscription(EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched"))
        self.create_subscription(
            SciencePumpStatus, "/science/pump_status", self._on_pump_status, qos_profile("telemetry")
        )
        self.reset_client = self.create_client(ResetScience, "/science/reset_safe_state")

        self.rover_status: Optional[RoverStatus] = None
        self.rover_status_time: Optional[float] = None
        self.estop: Optional[EmergencyStop] = None
        self.estop_time: Optional[float] = None
        self.pump_status: Optional[SciencePumpStatus] = None
        self.pump_status_time: Optional[float] = None
        self._heartbeat_sequence = 0
        self._command_sequence = 0
        self._science_sequence = 0
        self._estop_request_sequence = 0
        self._reset_future = None
        self._reset_request_time: Optional[float] = None
        self._signal_stop = False
        self.backend_name = self.backend_mode

    # ------------------------------------------------------------------ callbacks
    def _on_rover_status(self, msg: RoverStatus) -> None:
        self.rover_status = msg
        self.rover_status_time = time.monotonic()

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg
        self.estop_time = time.monotonic()

    def _on_pump_status(self, msg: SciencePumpStatus) -> None:
        self.pump_status = msg
        self.pump_status_time = time.monotonic()

    # ------------------------------------------------------------------ publish helpers
    def _publish_cmd(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def _publish_heartbeat(self, rover_fresh: bool, state: Optional[int] = None) -> None:
        msg = Heartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.source = "base_teleop"
        msg.sequence = self._heartbeat_sequence
        self._heartbeat_sequence += 1
        msg.state = int(state) if state is not None else (Heartbeat.RUNNING if rover_fresh else Heartbeat.DEGRADED)
        self.heartbeat_pub.publish(msg)

    def _publish_estop_request(self, reason: str) -> None:
        msg = EmergencyStopRequest()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_station"
        msg.engage = True
        msg.source = "base_teleop"
        msg.reason = reason or "teleoperation ended"
        msg.sequence = self._estop_request_sequence
        self._estop_request_sequence += 1
        self.estop_request_pub.publish(msg)

    def _handle_action(self, action: TeleopAction, core: TeleopCore, now: float) -> None:
        if action.kind == "servo":
            msg = ScienceServoCommand()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_station"
            msg.sequence = self._science_sequence
            msg.servo_id = int(action.servo_id)
            msg.command = int(action.command)
            msg.angle_deg = 0.0
            self._science_sequence += 1
            self.servo_pub.publish(msg)
        elif action.kind == "pump":
            msg = SciencePumpCommand()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_station"
            msg.sequence = self._science_sequence
            msg.pump_id = int(action.pump_id)
            msg.action = int(action.pump_action)
            self._science_sequence += 1
            self.pump_pub.publish(msg)
        elif action.kind == "all_pumps_off":
            msg = SciencePumpCommand()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_station"
            msg.sequence = self._science_sequence
            msg.pump_id = 0
            msg.action = _PUMP_ALL_OFF
            self._science_sequence += 1
            self.pump_pub.publish(msg)
        elif action.kind == "reset_science":
            if self._reset_future is not None and not self._reset_future.done():
                core.status_message = "Science reset already in progress"
                return
            if not self.reset_client.service_is_ready():
                core.status_message = "Science reset service unavailable (science_controller not running)"
                return
            request = ResetScience.Request()
            request.confirm = True
            request.requested_by = "base_teleop (two-key R confirmation)"
            self._reset_future = self.reset_client.call_async(request)
            self._reset_request_time = now
            core.status_message = "Science safe-state reset request sent; awaiting response"

    def _poll_service(self, core: TeleopCore, now: float) -> None:
        if self._reset_future is None:
            return
        if self._reset_future.done():
            try:
                response = self._reset_future.result()
                if response is None:
                    core.status_message = "Science reset failed: no response"
                else:
                    core.status_message = (
                        f"Science reset {'OK' if response.success else 'REFUSED'}: {response.message}"
                    )
                    if response.success:
                        self.get_logger().warning(f"Science safe-state reset accepted: {response.message}")
                    else:
                        self.get_logger().warning(f"Science safe-state reset refused: {response.message}")
            except Exception as exc:  # pragma: no cover - defensive service handling
                core.status_message = f"Science reset failed: {exc}"
            self._reset_future = None
            self._reset_request_time = None
        elif self._reset_request_time is not None and (now - self._reset_request_time) > 5.0:
            try:
                self._reset_future.cancel()
            except Exception:
                pass
            self._reset_future = None
            self._reset_request_time = None
            core.status_message = "Science reset timed out waiting for science_controller"

    # ------------------------------------------------------------------ context sync
    def _sync_context(self, core: TeleopCore, now: float) -> None:
        estop_fresh = self.estop is not None and self.estop_time is not None and (
            now - self.estop_time
        ) <= self.estop_message_timeout_s
        if estop_fresh and self.estop is not None:
            core.set_estop(bool(self.estop.active or self.estop.latched), bool(self.estop.latched))
        else:
            # Without a fresh latched E-stop state, teleop never assumes it is safe.
            core.set_estop(True, False)

        rover_fresh = self.rover_status is not None and self.rover_status_time is not None and (
            now - self.rover_status_time
        ) <= self.rover_status_timeout_s
        pump_fresh = (
            self.pump_status is not None
            and self.pump_status_time is not None
            and (now - self.pump_status_time) <= self.pump_feedback_timeout_s
            and rover_fresh
            and bool(self.rover_status.esp32_link_ok)
        )
        core.set_pump_feedback(self.pump_status.on_mask if (pump_fresh and self.pump_status) else 0, pump_fresh)

        if not estop_fresh:
            gate = "emergency-stop state unavailable or stale"
        elif core.estop_active:
            gate = "emergency stop is active/latched"
        elif not rover_fresh:
            gate = "rover status unavailable or stale"
        elif not self.rover_status.esp32_link_ok:
            gate = "ESP32 science link down"
        elif not self.rover_status.motion_allowed:
            gate = "rover safety has not enabled science/motion (waiting for links/heartbeat)"
        else:
            gate = ""
        core.science_gate_reason = gate

    # ------------------------------------------------------------------ UI
    def _render_ui(self, core: TeleopCore, now: float) -> List[str]:
        rover_fresh = self.rover_status is not None and self.rover_status_time is not None and (
            now - self.rover_status_time
        ) <= self.rover_status_timeout_s
        estop_fresh = self.estop is not None and self.estop_time is not None and (
            now - self.estop_time
        ) <= self.estop_message_timeout_s
        pump_fresh = self.pump_status is not None and self.pump_status_time is not None and (
            now - self.pump_status_time
        ) <= self.pump_feedback_timeout_s
        rover = self.rover_status if rover_fresh else None
        v, w = core.compute_command(now)
        active = core.active_movement_keys(now)
        if active:
            # Pygame uses the SHIFT modifier globally; terminal pulses carry
            # per-key uppercase (slow) information and can be mixed.
            if core.modifiers_slow():
                speed_mode = "SLOW"
            else:
                speed_mode = "SLOW" if all(slow for _k, _a, slow in active) else "NORMAL"
        else:
            speed_mode = "SLOW" if core.modifiers_slow() else "NORMAL"

        link = "ONLINE" if rover is not None else "OFFLINE/STALE"
        state = rover.state if rover is not None else "UNKNOWN"
        base_ok = "OK" if (rover is not None and rover.base_link_ok) else "NO"
        teensy = "OK" if (rover is not None and rover.teensy_link_ok) else "NO"
        esp32 = "OK" if (rover is not None and rover.esp32_link_ok) else "NO"
        lines = [
            "=" * 84,
            " VISHWA ROVER TELEOPERATION",
            "=" * 84,
            f" LINK      rover={link} ({state})   base_hb={base_ok}   teensy={teensy}   esp32={esp32}",
        ]
        if estop_fresh and self.estop is not None:
            estop_text = "LATCHED" if self.estop.latched else ("ACTIVE" if self.estop.active else "CLEAR")
            reason = self.estop.reason if self.estop.reason else "-"
            src = self.estop.source if self.estop.source else "-"
            lines.append(f" E-STOP    {estop_text}   source={src}   reason={reason}")
        else:
            lines.append(" E-STOP    UNKNOWN/STALE (teleop treats motion/science as inhibited)")
        lines.append(
            f" COMMAND   v={v:+.2f} m/s   w={w:+.2f} rad/s   mode={speed_mode}   "
            f"rover_cmd=({rover.cmd_linear_mps:+.2f}, {rover.cmd_angular_radps:+.2f})"
            if rover is not None
            else f" COMMAND   v={v:+.2f} m/s   w={w:+.2f} rad/s   mode={speed_mode}"
        )
        if rover is not None:
            motors = " ".join(f"{rpm:6.1f}" for rpm in rover.wheel_rpm)
            lines.append(f" MOTORS    rpm [FL ML RL FR MR RR]: {motors}")
            servo = " ".join(f"{a:5.1f}" for a in rover.servo_angle_deg)
            lines.append(f" SERVOS    deg [S1 S2 S3]: {servo}   (ESP32 trajectory positions, not measured)")
        else:
            lines.append(" MOTORS    rpm: n/a (rover status stale)")
            lines.append(" SERVOS    deg: n/a (rover status stale)")
        if pump_fresh and rover is not None and rover.esp32_link_ok and self.pump_status is not None:
            pump_on = int(self.pump_status.on_mask)
            states = []
            for i in range(5):
                configured = bool(self.pump_status.configured_mask & (1 << i))
                states.append(("ON " if (pump_on & (1 << i)) else "OFF") if configured else "N/C")
            lines.append(" PUMPS     [P1 P2 P3 P4 P5]: " + " ".join(states) + "   (from ESP32 feedback)")
        else:
            lines.append(" PUMPS     [P1 P2 P3 P4 P5]:  ?   ?   ?   ?   ?    (feedback stale/unavailable)")
        if rover is not None and rover.battery_valid:
            lines.append(f" BATTERY   {rover.battery_voltage:.2f} V   {rover.battery_percent:.0f}%")
        else:
            lines.append(" BATTERY   not available (no configured battery monitor/reading)")
        gate = core.science_gate_reason if core.science_gate_reason else "science commands enabled"
        lines.append(f" SCIENCE   {gate}")
        lines.append(f" STATUS    {core.status_message}")
        lines.append("-" * 84)
        lines.append(" W/S fwd/rev  A/D turn  Q/E rotate  SPACE stop  SHIFT slow  CTRL normal  ESC stop+exit")
        lines.append(" Servos: 1-9 (S1:1-3, S2:4-6, S3:7-9)   Pumps: Z X C V B toggle  F all OFF   R R reset")
        lines.append(" Backend: " + self.backend_name + ("   [true key-up]" if self.backend_name == "pygame" else "   [deadman pulses; hold or tap-repeat movement keys]"))
        return lines

    # ------------------------------------------------------------------ lifecycle
    def _on_signal(self, signum, _frame) -> None:
        self._signal_stop = True

    def _shutdown_sequence(self, reason: str) -> None:
        try:
            for _ in range(3):
                self._publish_cmd(0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.0)
                time.sleep(0.01)
            # Exiting teleoperation is a deliberate safety event: inform rover security
            # and let the heartbeat loss independently latch the rover as well.
            self._publish_estop_request(reason)
            deadline = time.monotonic() + 0.15
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
        except Exception:
            pass

    def run(self) -> int:
        backend = None
        ui: Optional[TtyUI] = None
        core = TeleopCore(self.cfg, time.monotonic())
        reason = "teleoperation terminated"
        try:
            backend, ui = create_backend(self.backend_mode)
            self.backend_name = str(getattr(backend, "name", self.backend_mode))
            backend.enter()
            ui.enter()
            self.get_logger().info(
                f"Teleoperation started with backend={self.backend_name}; "
                f"pumps unlock {self.cfg.pump_startup_grace_s:.2f}s after startup. ESC stops and exits."
            )
            old_int = signal.signal(signal.SIGINT, self._on_signal)
            old_term = signal.signal(signal.SIGTERM, self._on_signal)
            try:
                next_cmd = 0.0
                next_hb = 0.0
                next_ui = 0.0
                while rclpy.ok() and not core.exit_requested and not self._signal_stop:
                    events = backend.poll(0.01)
                    rclpy.spin_once(self, timeout_sec=0.0)
                    now = time.monotonic()
                    shift, ctrl = backend.get_modifiers()
                    core.set_modifiers(shift, ctrl)
                    for event in events:
                        if event.kind == "press":
                            if getattr(backend, "supports_keyup", False):
                                core.press(event.key, now)
                            else:
                                core.tap(event.key, now)
                        elif event.kind == "release" and getattr(backend, "supports_keyup", False):
                            core.release(event.key)
                        elif event.kind == "focus_lost":
                            core.set_focus_lost()
                            self._publish_cmd(0.0, 0.0)
                        elif event.kind == "quit":
                            core.exit_requested = True
                            core.exit_reason = "teleoperation window closed"
                    if core.exit_requested or self._signal_stop:
                        break
                    self._sync_context(core, now)
                    for action in core.drain_actions():
                        self._handle_action(action, core, now)
                    self._poll_service(core, now)
                    if now >= next_cmd:
                        next_cmd = now + 1.0 / self.command_rate_hz
                        v, w = core.compute_command(now)
                        self._publish_cmd(v, w)
                    if now >= next_hb:
                        next_hb = now + 1.0 / self.heartbeat_rate_hz
                        rover_fresh = (
                            self.rover_status_time is not None
                            and (now - self.rover_status_time) <= self.rover_status_timeout_s
                        )
                        self._publish_heartbeat(rover_fresh)
                    if now >= next_ui:
                        next_ui = now + 1.0 / self.ui_rate_hz
                        ui.render(self._render_ui(core, now))
                if self._signal_stop:
                    reason = "teleoperation process received termination signal"
                else:
                    reason = core.exit_reason or "teleoperation exited"
            finally:
                signal.signal(signal.SIGINT, old_int)
                signal.signal(signal.SIGTERM, old_term)
        except BackendError as exc:
            self.get_logger().fatal(f"Teleoperation backend error: {exc}")
            reason = "teleoperation backend failure"
            self._shutdown_sequence(reason)
            return 1
        finally:
            if backend is not None:
                try:
                    backend.close()
                except Exception:
                    pass
            if ui is not None:
                ui.close()
        self._shutdown_sequence(reason)
        self.get_logger().info(f"Teleoperation stopped ({reason}); zero velocity and E-stop request published")
        return 0


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = TeleopNode()
        return node.run()
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"teleop_node failed to start: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
