"""Base-station network/ROS-node diagnostics and rover diagnostics collector."""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import CameraStatus, Heartbeat, RoverStatus

from .network_diag import RollingPingStats, ping_once


def _kv(key: str, value) -> KeyValue:
    item = KeyValue()
    item.key = str(key)
    item.value = str(value)
    return item


@dataclass
class _PingTarget:
    name: str
    label: str
    host: str
    stats: RollingPingStats
    last_reachable: Optional[bool] = None
    last_rtt_ms: Optional[float] = None
    last_time: Optional[float] = None


class _PingWorker(threading.Thread):
    def __init__(self, target: _PingTarget, interval_s: float, timeout_s: float, results: "queue.Queue") -> None:
        super().__init__(name=f"vishwa-ping-{target.name}", daemon=True)
        self.target = target
        self.interval_s = interval_s
        self.timeout_s = timeout_s
        self.results = results
        self.stop_event = threading.Event()

    def run(self) -> None:
        while not self.stop_event.is_set():
            started = time.monotonic()
            reachable, rtt = ping_once(self.target.host, self.timeout_s)
            self.results.put((self.target.name, reachable, rtt, time.monotonic()))
            elapsed = time.monotonic() - started
            self.stop_event.wait(max(0.0, self.interval_s - elapsed))


class BaseDiagnosticsNode(Node):
    def __init__(self) -> None:
        super().__init__("diagnostics_node")
        self.publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 1.0).value)
        self.ping_interval_s = float(self.declare_parameter("ping_interval_s", 2.0).value)
        self.ping_timeout_s = float(self.declare_parameter("ping_timeout_s", 1.0).value)
        self.history_size = int(self.declare_parameter("history_size", 10).value)
        self.warn_latency_ms = float(self.declare_parameter("warn_latency_ms", 150.0).value)
        self.error_latency_ms = float(self.declare_parameter("error_latency_ms", 500.0).value)
        self.warn_loss_percent = float(self.declare_parameter("warn_loss_percent", 10.0).value)
        self.error_loss_percent = float(self.declare_parameter("error_loss_percent", 30.0).value)
        self.rover_heartbeat_timeout_s = float(self.declare_parameter("rover_heartbeat_timeout_s", 2.0).value)
        self.rover_status_timeout_s = float(self.declare_parameter("rover_status_timeout_s", 2.0).value)
        self.camera_status_timeout_s = float(self.declare_parameter("camera_status_timeout_s", 4.0).value)
        self.expected_rover_nodes = [
            str(n) for n in self.declare_parameter(
                "expected_rover_nodes",
                ["/motor_controller", "/teensy_bridge", "/safety_manager", "/science_controller", "/esp32_bridge", "/robot_state", "/camera_status", "/diagnostics_node"],
            ).value
        ]
        self.expected_base_nodes = [
            str(n) for n in self.declare_parameter(
                "expected_base_nodes", ["/teleop_node", "/dashboard_node", "/camera_viewer_node", "/diagnostics_node"]
            ).value
        ]
        for name, value in (
            ("publish_rate_hz", self.publish_rate_hz),
            ("ping_interval_s", self.ping_interval_s),
            ("ping_timeout_s", self.ping_timeout_s),
            ("warn_latency_ms", self.warn_latency_ms),
            ("error_latency_ms", self.error_latency_ms),
            ("rover_heartbeat_timeout_s", self.rover_heartbeat_timeout_s),
            ("rover_status_timeout_s", self.rover_status_timeout_s),
            ("camera_status_timeout_s", self.camera_status_timeout_s),
        ):
            if value <= 0.0:
                raise RuntimeError(f"{name} must be > 0")
        if self.history_size <= 0:
            raise RuntimeError("history_size must be > 0")

        target_defs = [
            ("link_rover_pi", "rover_pi", str(self.declare_parameter("rover_host", "192.168.10.20").value)),
            ("link_rover_radio", "rover_radio", str(self.declare_parameter("rover_radio_host", "192.168.10.3").value)),
            ("link_base_radio", "base_radio", str(self.declare_parameter("base_radio_host", "192.168.10.2").value)),
            ("link_camera_front", "camera_front", str(self.declare_parameter("camera_front_host", "192.168.10.101").value)),
            ("link_camera_rear", "camera_rear", str(self.declare_parameter("camera_rear_host", "192.168.10.102").value)),
        ]
        self.targets: Dict[str, _PingTarget] = {
            name: _PingTarget(name=name, label=label, host=host, stats=RollingPingStats(self.history_size))
            for name, label, host in target_defs
            if host
        }

        self.pub = self.create_publisher(DiagnosticArray, "/base/diagnostics", qos_profile("diagnostics"))
        self.create_subscription(Heartbeat, "/rover/heartbeat", self._on_rover_heartbeat, qos_profile("heartbeat"))
        self.create_subscription(RoverStatus, "/rover/status", self._on_rover_status, qos_profile("telemetry"))
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_rover_diagnostics, qos_profile("diagnostics"))
        self.create_subscription(CameraStatus, "/camera/front/status", lambda m: self._on_camera("front", m), qos_profile("state_latched"))
        self.create_subscription(CameraStatus, "/camera/rear/status", lambda m: self._on_camera("rear", m), qos_profile("state_latched"))

        self.rover_heartbeat_time: Optional[float] = None
        self.rover_heartbeat_source = ""
        self.rover_status_time: Optional[float] = None
        self.rover_status_state = ""
        self.rover_diag_time: Optional[float] = None
        self.rover_diag_count = 0
        self.camera_status: Dict[str, CameraStatus] = {}
        self.camera_time: Dict[str, float] = {}

        self._results: "queue.Queue" = queue.Queue()
        self._workers: List[_PingWorker] = []
        for target in self.targets.values():
            worker = _PingWorker(target, self.ping_interval_s, self.ping_timeout_s, self._results)
            self._workers.append(worker)
            worker.start()

        self.create_timer(1.0 / self.publish_rate_hz, self._publish)
        self.get_logger().info(
            f"Base diagnostics started: rate={self.publish_rate_hz} Hz ping_interval={self.ping_interval_s}s "
            f"targets={[(t.label, t.host) for t in self.targets.values()]}"
        )

    # ------------------------------------------------------------------ callbacks
    def _on_rover_heartbeat(self, msg: Heartbeat) -> None:
        self.rover_heartbeat_time = time.monotonic()
        self.rover_heartbeat_source = str(msg.source)

    def _on_rover_status(self, msg: RoverStatus) -> None:
        self.rover_status_time = time.monotonic()
        self.rover_status_state = str(msg.state)

    def _on_rover_diagnostics(self, msg: DiagnosticArray) -> None:
        self.rover_diag_time = time.monotonic()
        self.rover_diag_count = len(msg.status)

    def _on_camera(self, camera_id: str, msg: CameraStatus) -> None:
        self.camera_status[camera_id] = msg
        self.camera_time[camera_id] = time.monotonic()

    def _drain_ping_results(self) -> None:
        while True:
            try:
                name, reachable, rtt, timestamp = self._results.get_nowait()
            except queue.Empty:
                return
            target = self.targets.get(name)
            if target is None:
                continue
            target.stats.add(timestamp, reachable, rtt)
            target.last_reachable = bool(reachable)
            target.last_rtt_ms = rtt
            target.last_time = timestamp

    # ------------------------------------------------------------------ diagnostics
    def _link_status(self, target: _PingTarget) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = f"vishwa_base:{target.name}"
        status.hardware_id = "base_station"
        summary = target.stats.summary()
        status.values = [
            _kv("host", target.host),
            _kv("label", target.label),
            _kv("samples", summary.samples),
            _kv("received", summary.received),
            _kv("loss_percent", f"{summary.loss_percent:.1f}"),
            _kv("last_rtt_ms", f"{summary.last_rtt_ms:.2f}" if summary.last_rtt_ms is not None else "N/A"),
            _kv("average_rtt_ms", f"{summary.average_rtt_ms:.2f}" if summary.average_rtt_ms is not None else "N/A"),
            _kv("jitter_ms", f"{summary.jitter_ms:.2f}" if summary.jitter_ms is not None else "N/A"),
            _kv("last_reachable", target.last_reachable),
        ]
        if target.last_time is None or summary.samples == 0:
            status.level = DiagnosticStatus.WARN
            status.message = f"Waiting for first ping result for {target.label} ({target.host})"
            return status
        age = time.monotonic() - target.last_time
        if age > self.ping_interval_s + self.ping_timeout_s + 2.0:
            status.level = DiagnosticStatus.WARN
            status.message = f"Ping monitor stale (last result {age:.1f}s ago)"
            return status
        level = DiagnosticStatus.OK
        if summary.loss_percent >= self.error_loss_percent or not (target.last_reachable or False):
            level = DiagnosticStatus.ERROR
        elif summary.loss_percent >= self.warn_loss_percent:
            level = DiagnosticStatus.WARN
        current_rtt = summary.last_rtt_ms if summary.last_rtt_ms is not None else summary.average_rtt_ms
        if current_rtt is not None:
            if current_rtt >= self.error_latency_ms:
                level = DiagnosticStatus.ERROR
            elif current_rtt >= self.warn_latency_ms and level == DiagnosticStatus.OK:
                level = DiagnosticStatus.WARN
        status.level = level
        if not target.last_reachable:
            status.message = f"{target.label} unreachable ({target.host}); loss={summary.loss_percent:.0f}%"
        else:
            rtt_text = f"{summary.last_rtt_ms:.1f} ms" if summary.last_rtt_ms is not None else "n/a"
            status.message = f"{target.label} rtt={rtt_text} loss={summary.loss_percent:.0f}% avg={summary.average_rtt_ms:.1f} ms"
        return status

    def _rover_heartbeat_status(self) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_base:rover_heartbeat"
        status.hardware_id = "base_station"
        if self.rover_heartbeat_time is None:
            status.level = DiagnosticStatus.WARN
            status.message = "No /rover/heartbeat received yet (rover off, wireless down, or discovery issue)"
            return status
        age = time.monotonic() - self.rover_heartbeat_time
        status.values = [
            _kv("age_s", f"{age:.2f}"),
            _kv("source", self.rover_heartbeat_source),
            _kv("timeout_s", self.rover_heartbeat_timeout_s),
            _kv("rover_status_state", self.rover_status_state),
        ]
        if age > self.rover_heartbeat_timeout_s:
            status.level = DiagnosticStatus.ERROR
            status.message = f"Rover heartbeat stale ({age:.1f}s > {self.rover_heartbeat_timeout_s:.1f}s)"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"Rover heartbeat OK ({age:.1f}s ago)"
        return status

    def _rover_diag_status(self) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_base:rover_diagnostics"
        status.hardware_id = "base_station"
        if self.rover_status_time is None:
            status.level = DiagnosticStatus.WARN
            status.message = "No /rover/status received yet"
            return status
        age = time.monotonic() - self.rover_status_time
        diag_age = None if self.rover_diag_time is None else time.monotonic() - self.rover_diag_time
        status.values = [
            _kv("rover_status_age_s", f"{age:.2f}"),
            _kv("rover_status_state", self.rover_status_state),
            _kv("rover_diagnostics_age_s", f"{diag_age:.2f}" if diag_age is not None else "N/A"),
            _kv("rover_diagnostic_status_count", self.rover_diag_count),
        ]
        if age > self.rover_status_timeout_s:
            status.level = DiagnosticStatus.ERROR
            status.message = f"Rover status stale ({age:.1f}s)"
        elif diag_age is None or diag_age > 5.0:
            status.level = DiagnosticStatus.WARN
            status.message = "Rover diagnostics (/diagnostics) missing or stale"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"Rover status and diagnostics fresh (state={self.rover_status_state})"
        return status

    def _camera_status_diag(self, camera_id: str) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = f"vishwa_base:camera_{camera_id}_status"
        status.hardware_id = "base_station"
        msg = self.camera_status.get(camera_id)
        stamp = self.camera_time.get(camera_id)
        if msg is None or stamp is None:
            status.level = DiagnosticStatus.WARN
            status.message = f"No /camera/{camera_id}/status received yet"
            return status
        age = time.monotonic() - stamp
        status.values = [
            _kv("age_s", f"{age:.2f}"),
            _kv("state", msg.state),
            _kv("reachable", msg.reachable),
            _kv("codec", msg.codec),
            _kv("width", msg.width),
            _kv("height", msg.height),
            _kv("target_fps", msg.target_fps),
            _kv("target_bitrate_kbps", msg.target_bitrate_kbps),
        ]
        if age > self.camera_status_timeout_s:
            status.level = DiagnosticStatus.WARN
            status.message = f"Camera status stale ({age:.1f}s)"
        elif not msg.enabled:
            status.level = DiagnosticStatus.OK
            status.message = "Camera disabled in configuration"
        elif not msg.reachable:
            status.level = DiagnosticStatus.ERROR
            status.message = f"Camera {camera_id} unreachable (rover-side RTSP TCP probe failed)"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"Camera {camera_id} RTSP port reachable ({msg.width}x{msg.height}@{msg.target_fps})"
        return status

    def _ros_nodes_status(self) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_base:ros_nodes"
        status.hardware_id = "base_station"
        try:
            known = {name if name.startswith("/") else "/" + name for name in self.get_node_names()}
        except Exception:
            known = set()
        expected_rover = [n if n.startswith("/") else "/" + n for n in self.expected_rover_nodes]
        expected_base = [n if n.startswith("/") else "/" + n for n in self.expected_base_nodes]
        missing_rover = sorted(n for n in expected_rover if n not in known)
        missing_base = sorted(n for n in expected_base if n not in known)
        status.values = [
            _kv("known_node_count", len(known)),
            _kv("known_nodes", ",".join(sorted(known))),
            _kv("missing_rover_nodes", ",".join(missing_rover) or "none"),
            _kv("missing_base_nodes", ",".join(missing_base) or "none"),
        ]
        if missing_base:
            status.level = DiagnosticStatus.WARN
            status.message = "Missing local base node(s): " + ", ".join(missing_base)
        elif missing_rover:
            status.level = DiagnosticStatus.WARN
            status.message = "Missing rover node(s) in ROS graph: " + ", ".join(missing_rover)
        else:
            status.level = DiagnosticStatus.OK
            status.message = "All expected base and rover ROS nodes discovered"
        return status

    def _publish(self) -> None:
        self._drain_ping_results()
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        statuses = [self._link_status(t) for t in self.targets.values()]
        statuses.extend(
            [
                self._rover_heartbeat_status(),
                self._rover_diag_status(),
                self._camera_status_diag("front"),
                self._camera_status_diag("rear"),
                self._ros_nodes_status(),
            ]
        )
        array.status = statuses
        self.pub.publish(array)

    def stop_workers(self) -> None:
        for worker in self._workers:
            worker.stop_event.set()
        for worker in self._workers:
            worker.join(timeout=2.0)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = BaseDiagnosticsNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"diagnostics_node terminated: {exc}")
        else:
            print(f"diagnostics_node failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.stop_workers()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
