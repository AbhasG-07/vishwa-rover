import shutil
from pathlib import Path

import pytest
import yaml

from vishwa_base_bringup.config_validator import ConfigValidationError, validate_config_dir

SHARE_CONFIG = Path(__file__).resolve().parent.parent / "config"


def _copy_config(tmp_path, verified=True):
    dst = tmp_path / "config"
    shutil.copytree(SHARE_CONFIG, dst)
    meta = yaml.safe_load((dst / "metadata.yaml").read_text())
    meta["config_status"] = "VERIFIED" if verified else "UNVERIFIED_PLACEHOLDERS"
    (dst / "metadata.yaml").write_text(yaml.safe_dump(meta))
    return dst


def _edit(path, mutate):
    doc = yaml.safe_load(path.read_text())
    mutate(doc)
    path.write_text(yaml.safe_dump(doc))


def test_shipped_placeholders_refused_by_default():
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(SHARE_CONFIG), allow_unverified=False)
    assert "UNVERIFIED_PLACEHOLDERS" in str(excinfo.value)


def test_shipped_config_passes_when_unverified_allowed():
    loaded = validate_config_dir(str(SHARE_CONFIG), allow_unverified=True)
    assert set(loaded) == {
        "teleop.yaml",
        "joystick.yaml",
        "dashboard.yaml",
        "camera_viewer.yaml",
        "diagnostics.yaml",
    }


def test_verified_config_requires_replacing_placeholder_paths(tmp_path):
    cfg = _copy_config(tmp_path, verified=True)
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg))
    assert "placeholder" in str(excinfo.value).lower()
    for cam_id in ("front", "rear"):
        path = cfg / "cameras" / f"{cam_id}.yaml"
        _edit(path, lambda d: d["camera"].__setitem__("rtsp_path", f"/real/{cam_id}"))
    validate_config_dir(str(cfg))


def test_teleop_keymap_collision_is_rejected(tmp_path):
    cfg = _copy_config(tmp_path, verified=False)
    _edit(cfg / "teleop.yaml", lambda d: d["teleop_node"]["ros__parameters"].__setitem__("keymap_turn_left", ["w"]))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg), allow_unverified=True)
    assert "keymap" in str(excinfo.value)


def test_teleop_speed_and_pump_key_validation(tmp_path):
    cfg = _copy_config(tmp_path, verified=False)
    _edit(cfg / "teleop.yaml", lambda d: d["teleop_node"]["ros__parameters"].__setitem__("slow_linear_speed_mps", 9.0))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg), allow_unverified=True)
    assert "slow_linear_speed_mps" in str(excinfo.value)
    cfg2 = _copy_config(tmp_path / "two", verified=False)
    _edit(cfg2 / "teleop.yaml", lambda d: d["teleop_node"]["ros__parameters"].__setitem__("keymap_pump_toggle", ["z", "x"]))
    with pytest.raises(ConfigValidationError):
        validate_config_dir(str(cfg2), allow_unverified=True)


def test_missing_camera_and_bad_network(tmp_path):
    cfg = _copy_config(tmp_path, verified=False)
    (cfg / "cameras" / "rear.yaml").unlink()
    _edit(cfg / "network.yaml", lambda d: d["network"].__setitem__("ros_domain_id", 400))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg), allow_unverified=True)
    text = str(excinfo.value)
    assert "rear" in text and "ros_domain_id" in text


def test_joystick_config_validation(tmp_path):
    cfg = _copy_config(tmp_path, verified=False)
    validate_config_dir(str(cfg), allow_unverified=True)  # shipped joystick.yaml is valid
    _edit(
        cfg / "joystick.yaml",
        lambda d: d["joystick_node"]["ros__parameters"].__setitem__("estop_button", 6),
    )
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg), allow_unverified=True)
    assert "estop" in str(excinfo.value) and "deadman" in str(excinfo.value)
    cfg2 = _copy_config(tmp_path / "two", verified=False)
    _edit(
        cfg2 / "joystick.yaml",
        lambda d: d["joystick_node"]["ros__parameters"].__setitem__("stick_expo", 1.5),
    )
    with pytest.raises(ConfigValidationError):
        validate_config_dir(str(cfg2), allow_unverified=True)


def test_bad_diagnostics_and_viewer_settings(tmp_path):
    cfg = _copy_config(tmp_path, verified=False)
    _edit(
        cfg / "diagnostics.yaml",
        lambda d: d["diagnostics_node"]["ros__parameters"].__setitem__("history_size", 0),
    )
    _edit(cfg / "camera_viewer.yaml", lambda d: d["camera_viewer_node"]["ros__parameters"].__setitem__("backend", "vlc"))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg), allow_unverified=True)
    text = str(excinfo.value)
    assert "history_size" in text and "backend" in text
