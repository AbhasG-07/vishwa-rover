"""Command construction and backend selection for the base-station camera viewer."""

from __future__ import annotations

from typing import List, Optional

from vishwa_common.cameras import CameraConfig


def select_backend(requested: str, display_available: bool, ffplay_available: bool, gstreamer_available: bool) -> str:
    """Return 'ffplay', 'gstreamer' or 'none'."""
    requested = requested.lower()
    if requested == "none":
        return "none"
    if requested == "ffplay":
        return "ffplay" if (display_available and ffplay_available) else "none"
    if requested == "gstreamer":
        return "gstreamer" if (display_available and gstreamer_available) else "none"
    if requested == "auto":
        if display_available and ffplay_available:
            return "ffplay"
        if display_available and gstreamer_available:
            return "gstreamer"
        return "none"
    raise ValueError(f"Unknown camera viewer backend '{requested}'")


def build_ffplay_command(camera: CameraConfig, url: str) -> List[str]:
    return [
        "ffplay",
        "-hide_banner",
        "-loglevel", "warning",
        "-nostats",
        "-fflags", "nobuffer",
        "-flags", "low_delay",
        "-framedrop",
        "-rtsp_transport", camera.rtsp_transport,
        "-window_title", f"VISHWA - {camera.name}",
        "-x", str(camera.window_width),
        "-y", str(camera.window_height),
        "-left", str(camera.window_x),
        "-top", str(camera.window_y),
        "-i", url,
    ]


def build_gstreamer_command(camera: CameraConfig, url: str) -> List[str]:
    codec = camera.codec.upper().replace(".", "").replace("-", "")
    if codec in ("H265", "HEVC"):
        depay = ["rtph265depay", "h265parse", "avdec_h265"]
    else:
        depay = ["rtph264depay", "h264parse", "avdec_h264"]
    # GStreamer pipeline syntax is passed as discrete argv tokens.
    return [
        "gst-launch-1.0",
        "-q",
        "rtspsrc",
        f"location={url}",
        f"protocols={camera.rtsp_transport}",
        "latency=100",
        "drop-on-latency=true",
        "!",
        *depay,
        "!",
        "videoconvert",
        "!",
        "autovideosink",
        "sync=false",
    ]


def build_viewer_command(backend: str, camera: CameraConfig, url: str) -> Optional[List[str]]:
    if backend == "ffplay":
        return build_ffplay_command(camera, url)
    if backend == "gstreamer":
        return build_gstreamer_command(camera, url)
    return None
