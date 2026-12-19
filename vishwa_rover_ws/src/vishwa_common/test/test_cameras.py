import pytest

from vishwa_common.cameras import CameraConfig, CameraConfigError, load_camera_configs


def base_camera(**overrides):
    data = {
        "id": "front",
        "name": "Front camera",
        "enabled": True,
        "host": "192.168.10.101",
        "rtsp_port": 554,
        "rtsp_path": "/Streaming/Channels/101",
        "rtsp_transport": "tcp",
        "codec": "H.264",
        "width": 1280,
        "height": 720,
        "fps": 20,
        "bitrate_kbps": 2000,
    }
    data.update(overrides)
    return CameraConfig.from_mapping(data)


def test_camera_url_and_masking(monkeypatch):
    monkeypatch.setenv("CAM_USER", "admin")
    monkeypatch.setenv("CAM_PASS", "p@ss word")
    cfg = CameraConfig.from_mapping(
        {
            "id": "front",
            "host": "192.168.10.101",
            "rtsp_path": "/live",
            "username_env": "CAM_USER",
            "password_env": "CAM_PASS",
        }
    )
    assert cfg.rtsp_url() == "rtsp://admin:p%40ss%20word@192.168.10.101:554/live"
    assert cfg.masked_url() == "rtsp://192.168.10.101:554/live"
    assert "admin" not in cfg.masked_url() and "p%40ss" not in cfg.masked_url()


def test_camera_url_without_credentials(monkeypatch):
    monkeypatch.delenv("MISSING_USER", raising=False)
    cfg = CameraConfig.from_mapping(
        {"id": "rear", "host": "192.168.10.102", "rtsp_path": "/x", "username_env": "MISSING_USER"}
    )
    assert cfg.rtsp_url() == "rtsp://192.168.10.102:554/x"


@pytest.mark.parametrize(
    "overrides",
    [
        {"id": "bad id"},
        {"host": ""},
        {"rtsp_port": 0},
        {"rtsp_path": "no-slash"},
        {"rtsp_transport": "sctp"},
        {"width": 0},
        {"fps": -1},
        {"bitrate_kbps": 0},
        {"codec": "MJPEG"},
        {"username_env": "BAD-NAME"},
    ],
)
def test_camera_validation_rejects(overrides):
    with pytest.raises(CameraConfigError):
        base_camera(**overrides)


def test_load_directory_and_duplicates(tmp_path):
    (tmp_path / "front.yaml").write_text(
        "camera:\n  id: front\n  host: 192.168.10.101\n  rtsp_path: /front\n", encoding="utf-8"
    )
    (tmp_path / "rear.yaml").write_text(
        "camera:\n  id: rear\n  host: 192.168.10.102\n  rtsp_path: /rear\n  enabled: false\n", encoding="utf-8"
    )
    configs = load_camera_configs(str(tmp_path))
    assert [c.id for c in configs] == ["front", "rear"]
    assert configs[1].enabled is False
    (tmp_path / "dup.yaml").write_text(
        "camera:\n  id: front\n  host: 192.168.10.103\n  rtsp_path: /dup\n", encoding="utf-8"
    )
    with pytest.raises(CameraConfigError):
        load_camera_configs(str(tmp_path))
    with pytest.raises(CameraConfigError):
        load_camera_configs(str(tmp_path / "missing"))
