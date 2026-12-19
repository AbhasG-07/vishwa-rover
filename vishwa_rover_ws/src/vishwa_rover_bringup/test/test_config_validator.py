from pathlib import Path

import pytest
import yaml

from vishwa_rover_bringup.config_validator import ConfigValidationError, validate_config_dir


SHARE_CONFIG = Path(__file__).resolve().parent.parent / "config"


def test_shipped_placeholders_refused_by_default():
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(SHARE_CONFIG), allow_unverified=False)
    assert "UNVERIFIED_PLACEHOLDERS" in str(excinfo.value)


def test_shipped_config_passes_structural_validation_when_unverified_allowed():
    loaded = validate_config_dir(str(SHARE_CONFIG), allow_unverified=True)
    assert set(loaded) >= {"motors.yaml", "safety.yaml", "teensy_bridge.yaml", "camera_bridge.yaml"}


def _copy_config(tmp_path):
    import shutil

    dst = tmp_path / "config"
    shutil.copytree(SHARE_CONFIG, dst)
    meta = yaml.safe_load((dst / "metadata.yaml").read_text())
    meta["config_status"] = "VERIFIED"
    (dst / "metadata.yaml").write_text(yaml.safe_dump(meta))
    return dst


def test_verified_config_passes(tmp_path):
    cfg = _copy_config(tmp_path)
    validate_config_dir(str(cfg), allow_unverified=False)


def test_geometry_zero_is_rejected(tmp_path):
    cfg = _copy_config(tmp_path)
    p = cfg / "motors.yaml"
    doc = yaml.safe_load(p.read_text())
    doc["motor_controller"]["ros__parameters"]["wheel_radius_m"] = 0.0
    p.write_text(yaml.safe_dump(doc))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg))
    assert "wheel_radius_m" in str(excinfo.value)


def test_safety_and_science_and_network_errors_are_collected(tmp_path):
    cfg = _copy_config(tmp_path)
    p = cfg / "safety.yaml"
    doc = yaml.safe_load(p.read_text())
    doc["safety_manager"]["ros__parameters"]["base_heartbeat_timeout_s"] = 0.0
    p.write_text(yaml.safe_dump(doc))
    p = cfg / "science_controller.yaml"
    doc = yaml.safe_load(p.read_text())
    doc["science_controller"]["ros__parameters"]["servo_min_deg"] = [170.0, 170.0, 170.0]
    p.write_text(yaml.safe_dump(doc))
    p = cfg / "network.yaml"
    doc = yaml.safe_load(p.read_text())
    doc["network"]["ros_domain_id"] = 999
    doc["network"]["discovery"]["server_ip"] = "not-an-ip"
    p.write_text(yaml.safe_dump(doc))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg))
    text = str(excinfo.value)
    assert "base_heartbeat_timeout_s" in text
    assert "servo" in text
    assert "ros_domain_id" in text
    assert "server_ip" in text


def test_battery_enabled_requires_real_sysfs(tmp_path):
    cfg = _copy_config(tmp_path)
    p = cfg / "robot_state.yaml"
    doc = yaml.safe_load(p.read_text())
    params = doc["robot_state"]["ros__parameters"]
    params["battery_enabled"] = True
    params["battery_sysfs_path"] = str(tmp_path / "no_such_power_supply")
    p.write_text(yaml.safe_dump(doc))
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg))
    assert "voltage_now" in str(excinfo.value)


def test_missing_camera_profile_is_rejected(tmp_path):
    cfg = _copy_config(tmp_path)
    (cfg / "cameras" / "rear.yaml").unlink()
    with pytest.raises(ConfigValidationError) as excinfo:
        validate_config_dir(str(cfg))
    assert "rear" in str(excinfo.value)


def test_missing_custom_interfaces_placeholder_not_used():
    # Ensure the shipped files are valid YAML even though they contain placeholders.
    for path in SHARE_CONFIG.rglob("*.yaml"):
        assert yaml.safe_load(path.read_text()) is not None
