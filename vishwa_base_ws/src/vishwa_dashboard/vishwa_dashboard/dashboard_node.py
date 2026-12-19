"""Base-station dashboard node: rover status, battery, motors, science, link health."""

from __future__ import annotations

import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    CameraStatus,
    EmergencyStop,
    Heartbeat,
    RoverStatus,
    SciencePumpStatus,
    ScienceServoStatus,
)

from .dashboard_format import build_dashboard_lines, compact_summary

_LEVEL_NAMES = {
    DiagnosticStatus.OK: "OK",
    DiagnosticStatus.WARN: "WARN",
    DiagnosticStatus.ERROR: "ERROR",
    DiagnosticStatus.STALE: "STALE",
}


class DashboardNode(Node):
    def __init__(self) -> None:
        super().__init__("dashboard_node")
        self.tui = bool(self.declare_parameter("tui", False).value)
        self.log_period_s = float(self.declare_parameter("log_period_s", 10.0).value)
        self.stale_timeout_s = float(self.declare_parameter("stale_timeout_s", 1.5).value)
        self.ui_rate_hz = float(self.declare_parameter("ui_rate_hz", 2.0).value)
        for name, value in (
            ("log_period_s", self.log_period_s),
            ("stale_timeout_s", self.stale_timeout_s),
            ("ui_rate_hz", self.ui_rate_hz),
        ):
            if value <= 0.0:
                raise RuntimeError(f"{name} must be > 0")

        self.rover: Optional[RoverStatus] = None
        self.rover_time: Optional[float] = None
        self.estop: Optional[EmergencyStop] = None
        self.estop_time: Optional[float] = None
        self.pump: Optional[SciencePumpStatus] = None
        self.pump_time: Optional[float] = None
        self.servo: Optional[ScienceServoStatus] = None
        self.servo_time: Optional[float] = None
        self.heartbeat: Optional[Heartbeat] = None
        self.heartbeat_time: Optional[float] = None
        self.camera_status: Dict[str, CameraStatus] = {}
        self.camera_time: Dict[str, float] = {}
        self.base_diag: Dict[str, Tuple[int, str, float]] = {}
        self.rover_diag: Dict[str, Tuple[int, str, float]] = {}

        self.create_subscription(RoverStatus, "/rover/status", self._on_rover, qos_profile("telemetry"))
        self.create_subscription(EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched"))
        self.create_subscription(
            SciencePumpStatus, "/science/pump_status", self._on_pump, qos_profile("telemetry")
        )
        self.create_subscription(
            ScienceServoStatus, "/science/servo_status", self._on_servo, qos_profile("telemetry")
        )
        self.create_subscription(Heartbeat, "/rover/heartbeat", self._on_heartbeat, qos_profile("heartbeat"))
        self.create_subscription(DiagnosticArray, "/base/diagnostics", self._on_base_diag, qos_profile("diagnostics"))
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_rover_diag, qos_profile("diagnostics"))
        self.create_subscription(CameraStatus, "/camera/front/status", lambda m: self._on_camera("front", m), qos_profile("state_latched"))
        self.create_subscription(CameraStatus, "/camera/rear/status", lambda m: self._on_camera("rear", m), qos_profile("state_latched"))

        self._tui_active = False
        if self.tui and not sys.stdout.isatty():
            self.get_logger().warning("dashboard tui=true requested but stdout is not a TTY; using event log mode")
            self.tui = False
        if self.tui:
            sys.stdout.write("\x1b[?1049h\x1b[?25l\x1b[2J\x1b[H")
            sys.stdout.flush()
            self._tui_active = True
            self.create_timer(1.0 / self.ui_rate_hz, self._render_tui)
        self.create_timer(min(self.log_period_s, 0.5), self._event_log_tick)
        self._last_log_time = 0.0
        self._last_signature = None
        self.get_logger().info(f"Dashboard started (tui={self.tui}, log_period_s={self.log_period_s})")

    # ------------------------------------------------------------------ callbacks
    def _on_rover(self, msg: RoverStatus) -> None:
        self.rover = msg
        self.rover_time = time.monotonic()

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg
        self.estop_time = time.monotonic()

    def _on_pump(self, msg: SciencePumpStatus) -> None:
        self.pump = msg
        self.pump_time = time.monotonic()

    def _on_servo(self, msg: ScienceServoStatus) -> None:
        self.servo = msg
        self.servo_time = time.monotonic()

    def _on_heartbeat(self, msg: Heartbeat) -> None:
        self.heartbeat = msg
        self.heartbeat_time = time.monotonic()

    def _on_camera(self, camera_id: str, msg: CameraStatus) -> None:
        self.camera_status[camera_id] = msg
        self.camera_time[camera_id] = time.monotonic()

    def _on_base_diag(self, msg: DiagnosticArray) -> None:
        now = time.monotonic()
        for status in msg.status:
            self.base_diag[status.name] = (status.level, str(status.message), now)

    def _on_rover_diag(self, msg: DiagnosticArray) -> None:
        now = time.monotonic()
        for status in msg.status:
            self.rover_diag[status.name] = (status.level, str(status.message), now)

    # ------------------------------------------------------------------ rendering
    def _diagnostic_lines(self) -> List[str]:
        now = time.monotonic()
        result: List[str] = []
        for name in sorted(self.base_diag):
            level, message, stamp = self.base_diag[name]
            if now - stamp <= 5.0:
                result.append(f"{_LEVEL_NAMES.get(level, str(level)):5s} {name.removeprefix('vishwa_base:')}: {message}")
        for name in sorted(self.rover_diag):
            level, message, stamp = self.rover_diag[name]
            if now - stamp <= 5.0:
                result.append(f"{_LEVEL_NAMES.get(level, str(level)):5s} {name.removeprefix('vishwa_rover:')}: {message}")
        return result

    def _lines(self) -> List[str]:
        now = time.monotonic()
        cam_bits = []
        for cam_id in ("front", "rear"):
            status = self.camera_status.get(cam_id)
            fresh = cam_id in self.camera_time and (now - self.camera_time[cam_id]) <= 3.0
            if status is None or not fresh:
                cam_bits.append(f"{cam_id}=UNKNOWN")
            elif status.reachable:
                cam_bits.append(f"{cam_id}=ONLINE")
            else:
                cam_bits.append(f"{cam_id}={status.state}")
        lines = build_dashboard_lines(
            self.rover,
            None if self.rover_time is None else now - self.rover_time,
            self.estop,
            None if self.estop_time is None else now - self.estop_time,
            self.pump,
            None if self.pump_time is None else now - self.pump_time,
            stale_timeout_s=self.stale_timeout_s,
            diagnostics=self._diagnostic_lines(),
        )
        lines.insert(4, " CAMERAS   " + "   ".join(cam_bits))
        return lines

    def _render_tui(self) -> None:
        if not self._tui_active:
            return
        lines = self._lines()
        body = "\x1b[H" + "\r\n".join(f"{line}\x1b[K" for line in lines) + "\x1b[J"
        try:
            sys.stdout.write(body)
            sys.stdout.flush()
        except (BrokenPipeError, OSError):
            self._tui_active = False

    def _log_summary(self) -> None:
        now = time.monotonic()
        summary = compact_summary(
            self.rover,
            None if self.rover_time is None else now - self.rover_time,
            self.estop,
            None if self.estop_time is None else now - self.estop_time,
            self.stale_timeout_s,
        )
        cam_bits = []
        for cam_id in ("front", "rear"):
            status = self.camera_status.get(cam_id)
            fresh = cam_id in self.camera_time and (now - self.camera_time[cam_id]) <= 3.0
            cam_bits.append(f"{cam_id}={'ONLINE' if (status and fresh and status.reachable) else 'OFFLINE/UNKNOWN'}")
        self.get_logger().info(f"Dashboard: {summary} cameras={' '.join(cam_bits)}")

    def _event_log_tick(self) -> None:
        if self._tui_active:
            return  # TUI is the display in TUI mode; avoid corrupting it with logs.
        now = time.monotonic()
        rover_fresh = self.rover_time is not None and (now - self.rover_time) <= self.stale_timeout_s
        signature = (
            self.rover.state if (rover_fresh and self.rover is not None) else "OFFLINE",
            bool(self.rover is not None and rover_fresh and self.rover.estop_latched),
            bool(self.rover is not None and rover_fresh and self.rover.teensy_link_ok),
            bool(self.rover is not None and rover_fresh and self.rover.esp32_link_ok),
            bool(self.rover is not None and rover_fresh and self.rover.base_link_ok),
            self.estop.latched if (self.estop is not None and self.estop_time is not None and now - self.estop_time <= self.stale_timeout_s) else None,
        )
        if signature != self._last_signature:
            self._last_signature = signature
            text = (
                f"Dashboard event: state={signature[0]} estop_latched={signature[5]} "
                f"links(base={signature[4]}, teensy={signature[2]}, esp32={signature[3]})"
            )
            if signature[0] == "OFFLINE" or signature[5]:
                self.get_logger().warning(text)
            else:
                self.get_logger().info(text)
        if now - self._last_log_time >= self.log_period_s:
            self._last_log_time = now
            self._log_summary()

    def shutdown(self) -> None:
        if self._tui_active:
            try:
                sys.stdout.write("\x1b[0m\x1b[?25h\x1b[?1049l")
                sys.stdout.flush()
            except OSError:
                pass
            self._tui_active = False


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = DashboardNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"dashboard_node terminated: {exc}")
        else:
            print(f"dashboard_node failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
