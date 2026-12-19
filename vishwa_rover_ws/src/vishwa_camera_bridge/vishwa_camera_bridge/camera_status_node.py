"""Rover-side camera status node (TCP reachability only; video never enters DDS)."""

from __future__ import annotations

import queue
import threading
import time
from typing import Dict, List

import rclpy
from rclpy.node import Node

from vishwa_common.cameras import CameraConfig, CameraConfigError, load_camera_configs
from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import CameraStatus

from .probe import tcp_probe


class _ProbeWorker(threading.Thread):
    def __init__(self, camera: CameraConfig, interval_s: float, timeout_s: float, results: "queue.Queue") -> None:
        super().__init__(name=f"camera-probe-{camera.id}", daemon=True)
        self.camera = camera
        self.interval_s = interval_s
        self.timeout_s = timeout_s
        self.results = results
        self.stop_event = threading.Event()

    def run(self) -> None:
        while not self.stop_event.is_set():
            reachable, latency_ms = tcp_probe(self.camera.host, self.camera.rtsp_port, self.timeout_s)
            self.results.put((self.camera.id, reachable, latency_ms, time.monotonic()))
            self.stop_event.wait(self.interval_s)


class CameraStatusNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_status")
        config_dir = str(self.declare_parameter("config_dir", "").value)
        if not config_dir:
            from ament_index_python.packages import get_package_share_directory

            config_dir = get_package_share_directory("vishwa_camera_bridge") + "/config/cameras"
        self.publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 1.0).value)
        self.probe_timeout_s = float(self.declare_parameter("probe_timeout_s", 0.5).value)
        if self.publish_rate_hz <= 0.0 or self.probe_timeout_s <= 0.0:
            raise RuntimeError("publish_rate_hz and probe_timeout_s must be > 0")
        try:
            self.cameras: List[CameraConfig] = load_camera_configs(config_dir)
        except CameraConfigError as exc:
            raise RuntimeError(str(exc)) from exc

        self.camera_publishers: Dict[str, object] = {}
        self._last_state: Dict[str, str] = {}
        for camera in self.cameras:
            topic = f"/camera/{camera.id}/status"
            self.camera_publishers[camera.id] = self.create_publisher(CameraStatus, topic, qos_profile("state_latched"))
            self.get_logger().info(
                f"Camera '{camera.id}' status topic {topic}: "
                f"{'enabled' if camera.enabled else 'disabled'}, target={camera.codec} "
                f"{camera.width}x{camera.height}@{camera.fps} ~{camera.bitrate_kbps} kbps, "
                f"probe={camera.host}:{camera.rtsp_port} ({camera.masked_url()})"
            )

        self._results: "queue.Queue" = queue.Queue()
        self._workers: List[_ProbeWorker] = []
        self._next_disabled_publish = 0.0
        for camera in self.cameras:
            if camera.enabled:
                worker = _ProbeWorker(camera, 1.0 / self.publish_rate_hz, self.probe_timeout_s, self._results)
                self._workers.append(worker)
                worker.start()

        self.create_timer(0.05, self._drain_results)
        self.create_timer(1.0 / self.publish_rate_hz, self._publish_disabled)

    def _make_status(self, camera: CameraConfig, reachable: bool, latency_ms: float) -> CameraStatus:
        msg = CameraStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = camera.id
        msg.camera_id = camera.id
        msg.name = camera.name
        msg.enabled = camera.enabled
        msg.reachable = bool(reachable)
        msg.state = "ONLINE" if reachable else "UNREACHABLE"
        msg.codec = camera.codec
        msg.width = camera.width
        msg.height = camera.height
        msg.target_fps = camera.fps
        msg.target_bitrate_kbps = camera.bitrate_kbps
        msg.probe_latency_ms = float(latency_ms)
        return msg

    def _drain_results(self) -> None:
        while True:
            try:
                camera_id, reachable, latency_ms, _timestamp = self._results.get_nowait()
            except queue.Empty:
                return
            camera = next((c for c in self.cameras if c.id == camera_id), None)
            if camera is None:
                continue
            state = "ONLINE" if reachable else "UNREACHABLE"
            if self._last_state.get(camera_id) != state:
                self._last_state[camera_id] = state
                log = self.get_logger().info if reachable else self.get_logger().warning
                log(
                    f"Camera '{camera_id}' RTSP port {camera.host}:{camera.rtsp_port} is "
                    f"{'reachable' if reachable else 'NOT reachable'} (TCP probe only)"
                )
            self.camera_publishers[camera_id].publish(self._make_status(camera, reachable, latency_ms))

    def _publish_disabled(self) -> None:
        for camera in self.cameras:
            if camera.enabled:
                continue
            msg = self._make_status(camera, reachable=False, latency_ms=0.0)
            msg.state = "DISABLED"
            self.camera_publishers[camera.id].publish(msg)

    def stop_workers(self) -> None:
        for worker in self._workers:
            worker.stop_event.set()
        for worker in self._workers:
            worker.join(timeout=1.0)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = CameraStatusNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"camera_status terminated: {exc}")
        else:
            print(f"camera_status failed to start: {exc}")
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
