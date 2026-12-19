"""ROS 2 gamepad/joystick teleoperation node for the VISHWA base station.

Default mapping targets the connected Kzly Gamepad (DragonRise 0079:181c):
  LB (hold)           deadman enable for movement
  Left stick Y        forward / reverse (analog, spring return)
  Right stick X       turn left / right (analog, spring return)
  A                   stop motion immediately (deadman must be released/re-pressed)
  B                   latched emergency stop request
  Y or Select         all pumps OFF
  Start (twice)       science safe-state reset after confirmation
  D-pad Left/Right    select servo 1/2/3   } no command sent until X
  D-pad Up/Down       select preset 1/2/3  }
  X                   apply selected servo preset
  RB + D-pad L/R/U/D  toggle pump 1/2/3/4 (resolved from ESP32 feedback)
  RB + C              toggle pump 5

See docs/GAMEPAD_MAPPING.md. Every axis/button number is configurable in
config/joystick.yaml. The node publishes the same topics as keyboard teleop,
so run either keyboard or joystick teleop, not both at once.
"""

from __future__ import annotations

import math
import os
import select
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

from .backends import TtyUI
from .core import TeleopAction
from .joystick_core import JoystickConfig, JoystickConfigError, JoystickCore
from .joystick_device import (
    JoystickDeviceError,
    JsEvent,
    LinuxJoystick,
    open_joystick,
)

_PUMP_ALL_OFF = 2  # SciencePumpCommand.ACTION_ALL_OFF


class JoystickNode(Node):
    def __init__(self) -> None:
        super().__init__("joystick_node")
        self.device = str(
            self.declare_parameter("device", "/dev/input/by-id/usb-Kzly_Gamepad-joystick").value
        )
        self.device_fallback = str(self.declare_parameter("device_fallback", "/dev/input/js0").value)
        self.reconnect_interval_s = float(self.declare_parameter("reconnect_interval_s", 1.0).value)
        self.command_rate_hz = float(self.declare_parameter("command_rate_hz", 20.0).value)
        self.heartbeat_rate_hz = float(self.declare_parameter("heartbeat_rate_hz", 10.0).value)
        self.ui_rate_hz = float(self.declare_parameter("ui_rate_hz", 10.0).value)
        self.estop_message_timeout_s = float(self.declare_parameter("estop_message_timeout_s", 1.2).value)
        self.pump_feedback_timeout_s = float(self.declare_parameter("pump_feedback_timeout_s", 1.0).value)
        self.rover_status_timeout_s = float(self.declare_parameter("rover_status_timeout_s", 0.8).value)
        for name, value in (
            ("reconnect_interval_s", self.reconnect_interval_s),
            ("command_rate_hz", self.command_rate_hz),
            ("heartbeat_rate_hz", self.heartbeat_rate_hz),
            ("ui_rate_hz", self.ui_rate_hz),
            ("estop_message_timeout_s", self.estop_message_timeout_s),
            ("pump_feedback_timeout_s", self.pump_feedback_timeout_s),
            ("rover_status_timeout_s", self.rover_status_timeout_s),
        ):
            if value <= 0.0 or not math.isfinite(value):
                raise RuntimeError(f"{name} must be a finite value > 0")

        def tuple_int(name: str, default: List[int]) -> tuple:
            value = self.declare_parameter(name, default).value
            if isinstance(value, (int, float, str)):
                value = [value]
            return tuple(int(v) for v in value)

        try:
            self.cfg = JoystickConfig(
                axis_throttle=int(self.declare_parameter("axis_throttle", 1).value),
                axis_steer=int(self.declare_parameter("axis_steer", 2).value),
                axis_throttle_invert=bool(self.declare_parameter("axis_throttle_invert", True).value),
                axis_steer_invert=bool(self.declare_parameter("axis_steer_invert", True).value),
                stick_deadzone=float(self.declare_parameter("stick_deadzone", 0.08).value),
                stick_expo=float(self.declare_parameter("stick_expo", 0.30).value),
                max_linear_speed_mps=float(self.declare_parameter("max_linear_speed_mps", 0.45).value),
                max_angular_speed_radps=float(self.declare_parameter("max_angular_speed_radps", 0.70).value),
                deadman_buttons=tuple_int("deadman_buttons", [6]),
                stop_button=int(self.declare_parameter("stop_button", 0).value),
                estop_button=int(self.declare_parameter("estop_button", 1).value),
                apply_servo_button=int(self.declare_parameter("apply_servo_button", 3).value),
                all_pumps_off_buttons=tuple_int("all_pumps_off_buttons", [4, 10]),
                reset_science_button=int(self.declare_parameter("reset_science_button", 11).value),
                science_modifier_button=int(self.declare_parameter("science_modifier_button", 7).value),
                dpad_axis_x=int(self.declare_parameter("dpad_axis_x", 6).value),
                dpad_axis_y=int(self.declare_parameter("dpad_axis_y", 7).value),
                dpad_threshold=float(self.declare_parameter("dpad_threshold", 0.50).value),
                pump_dpad_pumps=tuple_int("pump_dpad_pumps", [1, 2, 3, 4]),
                pump_toggle_buttons=tuple_int("pump_toggle_buttons", [2]),
                pump_toggle_ids=tuple_int("pump_toggle_ids", [5]),
                pump_startup_grace_s=float(self.declare_parameter("pump_startup_grace_s", 1.5).value),
                reset_confirm_window_s=float(self.declare_parameter("reset_confirm_window_s", 3.0).value),
            )
            self.cfg.validate()
        except (JoystickConfigError, ValueError, TypeError) as exc:
            raise RuntimeError(f"Invalid joystick configuration: {exc}") from exc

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
        self._science_sequence = 0
        self._estop_request_sequence = 0
        self._reset_future = None
        self._reset_request_time: Optional[float] = None
        self._signal_stop = False
        self._next_open_log = 0.0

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

    # ------------------------------------------------------------------ publishing
    def _publish_cmd(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def _publish_heartbeat(self, rover_fresh: bool, joystick_present: bool) -> None:
        msg = Heartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.source = "base_joystick"
        msg.sequence = self._heartbeat_sequence
        self._heartbeat_sequence += 1
        msg.state = Heartbeat.RUNNING if (rover_fresh and joystick_present) else Heartbeat.DEGRADED
        self.heartbeat_pub.publish(msg)

    def _publish_estop_request(self, reason: str) -> None:
        msg = EmergencyStopRequest()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_station"
        msg.engage = True
        msg.source = "base_joystick"
        msg.reason = reason or "joystick teleoperation ended"
        msg.sequence = self._estop_request_sequence
        self._estop_request_sequence += 1
        self.estop_request_pub.publish(msg)

    # ------------------------------------------------------------------ context sync
    def _sync_context(self, core: JoystickCore, now: float) -> None:
        estop_fresh = self.estop is not None and self.estop_time is not None and (
            now - self.estop_time
        ) <= self.estop_message_timeout_s
        if estop_fresh and self.estop is not None:
            core.set_estop(bool(self.estop.active or self.estop.latched), bool(self.estop.latched))
        else:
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
        elif core.estop_active or core.estop_latched:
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

    # ------------------------------------------------------------------ action handling
    def _handle_action(self, action: TeleopAction, core: JoystickCore, now: float) -> None:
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
            request.requested_by = "base_joystick (Start-Start confirmation)"
            self._reset_future = self.reset_client.call_async(request)
            self._reset_request_time = now
            core.status_message = "Science safe-state reset request sent; awaiting response"

    def _poll_service(self, core: JoystickCore, now: float) -> None:
        if self._reset_future is None:
            return
        if self._reset_future.done():
            try:
                response = self._reset_future.result()
                if response is None:
                    core.status_message = "Science reset failed: no response"
                else:
                    core.status_message = f"Science reset {'OK' if response.success else 'REFUSED'}: {response.message}"
                    if response.success:
                        self.get_logger().warning(f"Science safe-state reset accepted: {response.message}")
                    else:
                        self.get_logger().warning(f"Science safe-state reset refused: {response.message}")
            except Exception as exc:  # pragma: no cover - defensive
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

    # ------------------------------------------------------------------ UI
    def _render_ui(
        self,
        core: JoystickCore,
        device: Optional[LinuxJoystick],
        last_device_error: str,
        now: float,
    ) -> List[str]:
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
        throttle, steer = core.stick_fractions()

        if device is not None:
            joy_text = (
                f"CONNECTED '{device.name or os.path.basename(device.path)}' {device.path} "
                f"(axes={device.axis_count}, buttons={device.button_count})"
            )
        else:
            joy_text = "WAITING " + (self.device or "<unset>") + (f"  [{last_device_error[:60]}]" if last_device_error else "")
        if core.inhibited:
            motion_state = "INHIBITED (E-stop active/latched)"
        elif core._stop_override:  # noqa: SLF001 - same package diagnostic display
            motion_state = "STOPPED (A held: release deadman and press again)"
        elif not core._deadman_ready():  # noqa: SLF001
            motion_state = "DEADMAN LOCKED (release LB then hold it again)"
        elif core._deadman_held():  # noqa: SLF001
            motion_state = "DEADMAN HELD (LB)"
        else:
            motion_state = "DEADMAN RELEASED (hold LB to move)"

        lines = [
            "=" * 92,
            " VISHWA ROVER JOYSTICK TELEOPERATION",
            "=" * 92,
            f" JOYSTICK  {joy_text}",
            f" MOTION    {motion_state}   throttle={throttle:+.2f}  steer={steer:+.2f}",
        ]
        if rover is not None:
            lines.append(
                f" LINK      rover=ONLINE ({rover.state})   base_hb={'OK' if rover.base_link_ok else 'NO'}   "
                f"teensy={'OK' if rover.teensy_link_ok else 'NO'}   esp32={'OK' if rover.esp32_link_ok else 'NO'}"
            )
        else:
            lines.append(" LINK      rover=OFFLINE/STALE (UNKNOWN)   base_hb=NO   teensy=NO   esp32=NO")
        if estop_fresh and self.estop is not None:
            estop_text = "LATCHED" if self.estop.latched else ("ACTIVE" if self.estop.active else "CLEAR")
            lines.append(
                f" E-STOP    {estop_text}   source={self.estop.source or '-'}   reason={self.estop.reason or '-'}"
            )
        else:
            lines.append(" E-STOP    UNKNOWN/STALE (teleop treats motion/science as inhibited)")
        lines.append(
            f" COMMAND   v={v:+.2f} m/s   w={w:+.2f} rad/s   (max {self.cfg.max_linear_speed_mps:.2f} m/s, "
            f"{self.cfg.max_angular_speed_radps:.2f} rad/s)"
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
            states = []
            for i in range(5):
                configured = bool(self.pump_status.configured_mask & (1 << i))
                states.append(("ON " if (self.pump_status.on_mask & (1 << i)) else "OFF") if configured else "N/C")
            lines.append(" PUMPS     [P1 P2 P3 P4 P5]: " + " ".join(states) + "   (from ESP32 feedback)")
        else:
            lines.append(" PUMPS     [P1 P2 P3 P4 P5]:  ?   ?   ?   ?   ?    (feedback stale/unavailable)")
        if rover is not None and rover.battery_valid:
            lines.append(f" BATTERY   {rover.battery_voltage:.2f} V   {rover.battery_percent:.0f}%")
        else:
            lines.append(" BATTERY   not available (no configured battery monitor/reading)")
        lines.append(
            f" PRESET    selected servo {core.selected_servo}, preset {core.selected_preset}   "
            f"(D-pad L/R servo, U/D preset, X applies)"
        )
        lines.append(f" SCIENCE   {core.science_gate_reason or 'science commands enabled'}")
        lines.append(f" STATUS    {core.status_message}")
        lines.append("-" * 92)
        lines.append(" LB hold = deadman | L-stick Y = fwd/rev | R-stick X = turn | A stop | B E-STOP")
        lines.append(" Y/Select all pumps OFF | Start x2 science reset | RB+D-pad L/R/U/D pumps 1/2/3/4 | RB+C pump 5")
        lines.append(" Ctrl-C / SIGTERM = zero velocity + latched E-stop request + exit")
        return lines

    # ------------------------------------------------------------------ lifecycle
    def _on_signal(self, _signum, _frame) -> None:
        self._signal_stop = True

    def _shutdown_sequence(self, reason: str) -> None:
        try:
            for _ in range(3):
                self._publish_cmd(0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.0)
                time.sleep(0.01)
            self._publish_estop_request(reason)
            deadline = time.monotonic() + 0.15
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
        except Exception:
            pass

    def run(self) -> int:
        ui = TtyUI(read_write=False)
        ui.enter()
        core = JoystickCore(self.cfg, time.monotonic())
        device: Optional[LinuxJoystick] = None
        ever_connected = False
        last_device_error = ""
        next_connect_time = 0.0
        reason = "joystick teleoperation terminated"
        old_int = signal.signal(signal.SIGINT, self._on_signal)
        old_term = signal.signal(signal.SIGTERM, self._on_signal)
        try:
            next_cmd = 0.0
            next_hb = 0.0
            next_ui = 0.0
            while rclpy.ok() and not self._signal_stop:
                now = time.monotonic()
                if device is None and now >= next_connect_time:
                    next_connect_time = now + self.reconnect_interval_s
                    try:
                        device = open_joystick(self.device, self.device_fallback)
                        core.reset_inputs()
                        core.reset_pump_grace(now)
                        core.status_message = "Joystick connected; hold LB and move sticks to drive"
                        ever_connected = True
                        last_device_error = ""
                        self.get_logger().info(
                            f"Opened joystick '{device.name}' at {device.path} "
                            f"(axes={device.axis_count}, buttons={device.button_count})"
                        )
                    except JoystickDeviceError as exc:
                        device = None
                        last_device_error = str(exc)
                        if now >= self._next_open_log:
                            self._next_open_log = now + 10.0
                            self.get_logger().warning(
                                f"Joystick not available ({self.device}); retrying every "
                                f"{self.reconnect_interval_s:.1f}s: {exc}"
                            )

                events = []
                device_error = ""
                if device is not None:
                    try:
                        ready, _, _ = select.select([device.fileno()], [], [], 0.01)
                        if ready:
                            events = device.read_events()
                    except (OSError, ValueError, JoystickDeviceError) as exc:
                        device_error = str(exc)
                    rclpy.spin_once(self, timeout_sec=0.0)
                    if device_error:
                        try:
                            device.close()
                        except Exception:
                            pass
                        device = None
                        last_device_error = device_error
                        next_connect_time = time.monotonic() + self.reconnect_interval_s
                        core.reset_inputs()
                        self._publish_cmd(0.0, 0.0)
                        if ever_connected:
                            self._publish_estop_request(f"Joystick disconnected: {device_error}")
                            core.request_local_estop("Joystick disconnected; E-stop requested")
                            self.get_logger().error(
                                f"Joystick disconnected ({device_error}); zero velocity published and E-stop requested"
                            )
                        continue
                    for event in events:
                        self._dispatch_event(core, event, time.monotonic())
                    request = core.take_estop_request()
                    if request is not None:
                        self._publish_estop_request(request)
                        self.get_logger().error("E-STOP requested by joystick button B")
                else:
                    rclpy.spin_once(self, timeout_sec=0.03)

                if self._signal_stop:
                    break
                now = time.monotonic()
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
                    self._publish_heartbeat(rover_fresh, device is not None)
                if now >= next_ui:
                    next_ui = now + 1.0 / self.ui_rate_hz
                    ui.render(self._render_ui(core, device, last_device_error, now))
            if self._signal_stop:
                reason = "joystick teleoperation process received termination signal"
            elif core._local_estop:  # noqa: SLF001
                reason = "joystick teleoperation ended while E-stop request was pending"
        finally:
            signal.signal(signal.SIGINT, old_int)
            signal.signal(signal.SIGTERM, old_term)
            if device is not None:
                try:
                    device.close()
                except Exception:
                    pass
            ui.close()
            self._shutdown_sequence(reason)
        self.get_logger().info(f"Joystick teleoperation stopped ({reason}); zero velocity and E-stop request published")
        return 0

    def _dispatch_event(self, core: JoystickCore, event: JsEvent, now: float) -> None:
        if event.is_axis:
            core.axis(event.number, event.value, event.initial, now)
        elif event.is_button:
            core.button(event.number, event.value != 0, event.initial, now)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = JoystickNode()
        return node.run()
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"joystick_node failed: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
