from vishwa_common.cameras import CameraConfig
from vishwa_camera_viewer.viewer import (
    build_ffplay_command,
    build_gstreamer_command,
    build_viewer_command,
    select_backend,
)


def camera(**overrides):
    data = {
        "id": "front",
        "name": "Front camera",
        "host": "192.168.10.101",
        "rtsp_port": 554,
        "rtsp_path": "/live",
        "rtsp_transport": "tcp",
        "codec": "H.264",
        "width": 1280,
        "height": 720,
        "fps": 20,
        "bitrate_kbps": 2000,
        "window_width": 960,
        "window_height": 540,
        "window_x": 20,
        "window_y": 30,
    }
    data.update(overrides)
    return CameraConfig.from_mapping(data)


def test_backend_selection():
    assert select_backend("none", True, True, True) == "none"
    assert select_backend("auto", False, True, True) == "none"
    assert select_backend("auto", True, True, True) == "ffplay"
    assert select_backend("auto", True, False, True) == "gstreamer"
    assert select_backend("auto", True, False, False) == "none"
    assert select_backend("ffplay", True, False, True) == "none"
    assert select_backend("gstreamer", True, False, True) == "gstreamer"
    assert select_backend("ffplay", False, True, True) == "none"


def test_ffplay_command_is_low_latency_and_uses_transport():
    cmd = build_ffplay_command(camera(rtsp_transport="udp"), "rtsp://u:p@192.168.10.101:554/live")
    assert cmd[0] == "ffplay"
    for required in ("-fflags", "nobuffer", "-flags", "low_delay", "-framedrop"):
        assert required in cmd
    i = cmd.index("-rtsp_transport")
    assert cmd[i + 1] == "udp"
    assert cmd[cmd.index("-window_title") + 1] == "VISHWA - Front camera"
    assert cmd[cmd.index("-x") + 1] == "960" and cmd[cmd.index("-y") + 1] == "540"
    assert cmd[cmd.index("-left") + 1] == "20" and cmd[cmd.index("-top") + 1] == "30"
    assert cmd[-1] == "rtsp://u:p@192.168.10.101:554/live"


def test_gstreamer_command_codec_and_transport():
    cmd = build_gstreamer_command(camera(codec="H.265", rtsp_transport="tcp"), "rtsp://host/live")
    assert cmd[0] == "gst-launch-1.0"
    assert "location=rtsp://host/live" in cmd and "protocols=tcp" in cmd
    assert "rtph265depay" in cmd and "avdec_h265" in cmd
    assert "sync=false" in cmd
    h264 = build_viewer_command("gstreamer", camera(), "rtsp://host/live")
    assert "rtph264depay" in h264 and "avdec_h264" in h264
    assert build_viewer_command("none", camera(), "rtsp://host/live") is None
