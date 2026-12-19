"""Base-station viewer for two independent RTSP camera streams.

Video is decoded by ffplay/GStreamer outside ROS 2 DDS. The node only launches
and supervises viewer processes and tracks camera reachability status topics.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node

from vishwa_common.cameras import CameraConfig, CameraConfigError, load_camera_configs
from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import CameraStatus

from .viewer import build_viewer_command, select_backend


@dataclass
class _ViewerProcess:
    camera: CameraConfig
    process: Optional[subprocess.Popen] = None
    next_start_time: float = 0.0
    next_status_time: float = 0.0


class CameraViewerNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_viewer_node")
        config_dir = str(self.declare_parameter("config_dir", "").value)
        if not config_dir:
            from ament_index_python.packages import get_package_share_directory

            config_dir = get_package_share_directory("vishwa_camera_viewer") + "/config/cameras"
        requested_backend = str(self.declare_parameter("backend", "auto").value).lower()
        self.auto_start_when_reachable = bool(
            self.declare_parameter("auto_start_when_reachable", True).value
        )
        self.restart_delay_s = float(self.declare_parameter("restart_delay_s", 2.0).value)
        self.camera_status_timeout_s = float(self.declare_parameter("camera_status_timeout_s", 2.5).value)
        self.supervise_rate_hz = float(self.declare_parameter("supervise_rate_hz", 2.0).value)
        if requested_backend not in ("auto", "ffplay", "gstreamer", "none"):
            raise RuntimeError(f"Unsupported camera viewer backend '{requested_backend}'")
        try:
            cameras: List[CameraConfig] = load_camera_configs(config_dir)
        except CameraConfigError as exc:
            raise RuntimeError(str(exc)) from exc

        display_available = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        self.backend = select_backend(
            requested_backend,
            display_available,
            shutil.which("ffplay") is not None,
            shutil.which("gst-launch-1.0") is not None,
        )
        if requested_backend in ("ffplay", "gstreamer") and self.backend != requested_backend:
            self.get_logger().error(
                f"Requested viewer backend '{requested_backend}' is unavailable; no video windows will open"
            )
        elif self.backend == "none":
            self.get_logger().warning(
                "Camera viewer backend is 'none' (headless or disabled): only camera status is monitored"
            )

        self.cameras: Dict[str, CameraConfig] = {camera.id: camera for camera in cameras}
        self.viewers: Dict[str, _ViewerProcess] = {
            camera.id: _ViewerProcess(camera=camera) for camera in cameras
        }
        self.reachable: Dict[str, bool] = {}
        self.reachable_time: Dict[str, float] = {}
        self._last_reach_log: Dict[str, bool] = {}
        self._closed = False

        for camera in cameras:
            if camera.enabled and self.backend != "none":
                self.get_logger().info(
                    f"Camera '{camera.id}' viewer configured: {'/'.join(build_viewer_command(self.backend, camera, camera.masked_url()) or [])}"
                )
            self.create_subscription(
                CameraStatus,
                f"/camera/{camera.id}/status",
                lambda msg, cam_id=camera.id: self._on_camera_status(cam_id, msg),
                qos_profile("state_latched"),
            )
        self.create_timer(1.0 / max(self.supervise_rate_hz, 0.1), self._supervise)

    def _on_camera_status(self, camera_id: str, msg: CameraStatus) -> None:
        now = time.monotonic()
        self.reachable[camera_id] = bool(msg.reachable)
        self.reachable_time[camera_id] = now
        previous = self._last_reach_log.get(camera_id)
        if previous is None or previous != bool(msg.reachable):
            self._last_reach_log[camera_id] = bool(msg.reachable)
            if msg.reachable:
                self.get_logger().info(f"Camera '{camera_id}' reported ONLINE: {msg.state}")
            else:
                self.get_logger().warning(f"Camera '{camera_id}' reported {msg.state}")

    def _camera_reachable(self, camera_id: str, now: float) -> bool:
        return bool(self.reachable.get(camera_id, False)) and (
            now - self.reachable_time.get(camera_id, 0.0) <= self.camera_status_timeout_s
        )

    def _spawn(self, viewer: _ViewerProcess, now: float) -> None:
        if self._closed or self.backend == "none" or viewer.process is not None:
            return
        if not viewer.camera.enabled:
            return
        if self.auto_start_when_reachable and not self._camera_reachable(viewer.camera.id, now):
            return
        if now < viewer.next_start_time:
            return
        url = viewer.camera.rtsp_url()
        command = build_viewer_command(self.backend, viewer.camera, url)
        if command is None:
            return
        try:
            viewer.process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                close_fds=True,
            )
            self.get_logger().info(
                f"Started {self.backend} viewer for camera '{viewer.camera.id}' "
                f"({viewer.camera.width}x{viewer.camera.height}@{viewer.camera.fps}, "
                f"transport={viewer.camera.rtsp_transport}); pid={viewer.process.pid}"
            )
        except OSError as exc:
            viewer.process = None
            viewer.next_start_time = now + self.restart_delay_s
            self.get_logger().error(f"Could not start {self.backend} for camera '{viewer.camera.id}': {exc}")

    def _stop_process(self, viewer: _ViewerProcess, reason: str) -> None:
        process = viewer.process
        viewer.process = None
        if process is None:
            return
        self.get_logger().info(f"Stopping viewer for camera '{viewer.camera.id}' ({reason})")
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError, OSError):
            try:
                process.terminate()
            except OSError:
                pass
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError, OSError):
                try:
                    process.kill()
                except OSError:
                    pass

    def _supervise(self) -> None:
        if self._closed:
            return
        now = time.monotonic()
        for camera_id, viewer in self.viewers.items():
            camera = viewer.camera
            if not camera.enabled:
                continue
            reachable = self._camera_reachable(camera_id, now)
            if viewer.process is not None:
                return_code = viewer.process.poll()
                if return_code is not None:
                    self.get_logger().warning(
                        f"Viewer for camera '{camera_id}' exited with code {return_code}; "
                        f"will restart in {self.restart_delay_s:.1f}s if camera is reachable"
                    )
                    viewer.process = None
                    viewer.next_start_time = now + self.restart_delay_s
                elif self.auto_start_when_reachable and not reachable:
                    self._stop_process(viewer, "camera unreachable per status")
                    viewer.next_start_time = now + self.restart_delay_s
            if viewer.process is None:
                if self.auto_start_when_reachable and not reachable:
                    # Periodic informational status, not an error.
                    if now >= viewer.next_status_time:
                        viewer.next_status_time = now + 10.0
                        self.get_logger().info(
                            f"Waiting for camera '{camera_id}' status ONLINE before opening viewer "
                            f"(topic /camera/{camera_id}/status)"
                        )
                    continue
                self._spawn(viewer, now)

    def shutdown(self) -> None:
        self._closed = True
        for viewer in self.viewers.values():
            if viewer.process is not None:
                self._stop_process(viewer, "viewer node shutting down")


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = CameraViewerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"camera_viewer_node terminated: {exc}")
        else:
            print(f"camera_viewer_node failed to start: {exc}")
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
