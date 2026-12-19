"""Configuration validation for the VISHWA rover workspace.

The launch file calls validate_config_dir() before starting any node. This
prevents hardware-dependent nodes from starting with incomplete/placeholder
configuration unless explicitly overridden for bench testing.
"""

from __future__ import annotations

import ipaddress
import os
from pathlib import Path
from typing import Dict, List

import yaml

from vishwa_common.cameras import CameraConfigError, load_camera_configs
from vishwa_motor_controller.kinematics import ConfigError as DriveConfigError
from vishwa_motor_controller.kinematics import DriveConfig
from vishwa_science_controller.validation import ScienceConfig, ScienceConfigError
from vishwa_safety.safety_core import SafetyConfig

REQUIRED_NODE_FILES = {
    "motors.yaml": "motor_controller",
    "teensy_bridge.yaml": "teensy_bridge",
    "esp32_bridge.yaml": "esp32_bridge",
    "science_controller.yaml": "science_controller",
    "safety.yaml": "safety_manager",
    "robot_state.yaml": "robot_state",
    "diagnostics.yaml": "diagnostics_node",
    "camera_bridge.yaml": "camera_status",
}


class ConfigValidationError(ValueError):
    pass


def _load_yaml(path: Path) -> dict:
    if not path.is_file():
        raise ConfigValidationError(f"missing configuration file: {path}")
    try:
        with path.open("r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigValidationError(f"{path}: cannot parse YAML: {exc}") from exc
    if not isinstance(data, dict):
        raise ConfigValidationError(f"{path}: top level must be a mapping")
    return data


def _node_params(doc: dict, node_name: str, file_path: Path) -> dict:
    if node_name not in doc or not isinstance(doc[node_name], dict):
        raise ConfigValidationError(f"{file_path}: missing top-level '{node_name}' mapping")
    params = doc[node_name].get("ros__parameters")
    if not isinstance(params, dict):
        raise ConfigValidationError(f"{file_path}: missing '{node_name}.ros__parameters' mapping")
    return params


def _expect_number(errors: List[str], name: str, value) -> None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        errors.append(f"{name} must be numeric (got {value!r})")
        return
    if number != number or number in (float("inf"), float("-inf")):
        errors.append(f"{name} must be finite")


def _validate_network(path: Path, errors: List[str]) -> None:
    try:
        doc = _load_yaml(path)
    except ConfigValidationError as exc:
        errors.append(str(exc))
        return
    net = doc.get("network")
    if not isinstance(net, dict):
        errors.append(f"{path}: missing top-level 'network' mapping")
        return
    try:
        domain = int(net["ros_domain_id"])
        if not 0 <= domain <= 232:
            errors.append(f"network.ros_domain_id must be 0..232 (got {domain})")
    except (KeyError, TypeError, ValueError):
        errors.append("network.ros_domain_id must be an integer")
    if net.get("rmw_implementation") != "rmw_fastrtps_cpp":
        errors.append("network.rmw_implementation must be 'rmw_fastrtps_cpp'")
    if bool(net.get("ros_localhost_only", False)):
        errors.append("network.ros_localhost_only must be false for base<->rover communication")
    for side in ("base", "rover"):
        section = net.get(side)
        if not isinstance(section, dict):
            errors.append(f"network.{side} mapping missing")
            continue
        for key in ("computer_ip", "radio_ip"):
            try:
                ipaddress.IPv4Address(str(section[key]))
            except (KeyError, ValueError):
                errors.append(f"network.{side}.{key} must be a valid IPv4 address")
        if not str(section.get("interface", "")).strip():
            errors.append(f"network.{side}.interface must be set (interface name placeholder is OK before VERIFIED)")
    cameras = net.get("cameras")
    if not isinstance(cameras, dict) or not cameras:
        errors.append("network.cameras mapping missing")
    else:
        for cam_id, address in cameras.items():
            try:
                ipaddress.IPv4Address(str(address))
            except ValueError:
                errors.append(f"network.cameras.{cam_id} must be a valid IPv4 address")
    disc = net.get("discovery")
    if not isinstance(disc, dict):
        errors.append("network.discovery mapping missing")
    else:
        if disc.get("mode") != "discovery_server":
            errors.append("network.discovery.mode must be 'discovery_server' (recommended for the bridged link)")
        try:
            ipaddress.IPv4Address(str(disc["server_ip"]))
        except (KeyError, ValueError):
            errors.append("network.discovery.server_ip must be a valid IPv4 address")
        try:
            port = int(disc["server_port"])
            if not 1024 <= port <= 65535:
                errors.append("network.discovery.server_port must be 1024..65535")
        except (KeyError, TypeError, ValueError):
            errors.append("network.discovery.server_port must be an integer")
        prefix = str(disc.get("server_guid_prefix", ""))
        parts = prefix.split(".")
        if len(parts) != 12 or any(len(p) != 2 for p in parts):
            errors.append("network.discovery.server_guid_prefix must contain 12 dot-separated hex bytes")


def validate_config_dir(config_dir: str, allow_unverified: bool = False) -> Dict[str, dict]:
    config_path = Path(config_dir)
    errors: List[str] = []
    if not config_path.is_dir():
        raise ConfigValidationError(f"configuration directory not found: {config_dir}")

    metadata = _load_yaml(config_path / "metadata.yaml")
    status = str(metadata.get("config_status", "UNKNOWN"))
    if status != "VERIFIED" and not allow_unverified:
        errors.append(
            f"config_status is '{status}', not 'VERIFIED'. Fill and verify every PLACEHOLDER in "
            "config/*.yaml and firmware/*/config.h, set metadata.yaml config_status: VERIFIED, or "
            "explicitly pass allow_unverified_config:=true for bench/software-only testing."
        )

    loaded: Dict[str, dict] = {}
    for filename, node_name in REQUIRED_NODE_FILES.items():
        path = config_path / filename
        try:
            doc = _load_yaml(path)
            params = _node_params(doc, node_name, path)
            loaded[filename] = params
        except ConfigValidationError as exc:
            errors.append(str(exc))
            loaded[filename] = {}
            params = {}

        if filename == "motors.yaml" and params:
            try:
                DriveConfig.from_params(params).validate()
            except (DriveConfigError, KeyError, TypeError, ValueError) as exc:
                errors.append(f"{filename}: {exc}")
        elif filename == "science_controller.yaml" and params:
            try:
                ScienceConfig.from_params(params).validate()
            except (ScienceConfigError, KeyError, TypeError, ValueError) as exc:
                errors.append(f"{filename}: {exc}")
            if "status_timeout_s" in params and float(params["status_timeout_s"]) <= 0.0:
                errors.append(f"{filename}: status_timeout_s must be > 0")
        elif filename == "safety.yaml" and params:
            try:
                safety_cfg = SafetyConfig(
                    base_heartbeat_timeout_s=float(params["base_heartbeat_timeout_s"]),
                    cmd_vel_timeout_s=float(params["cmd_vel_timeout_s"]),
                    teensy_status_timeout_s=float(params["teensy_status_timeout_s"]),
                    teensy_feedback_timeout_s=float(params["teensy_feedback_timeout_s"]),
                    esp32_status_timeout_s=float(params["esp32_status_timeout_s"]),
                    motor_controller_timeout_s=float(params["motor_controller_timeout_s"]),
                    require_base_heartbeat=bool(params["require_base_heartbeat"]),
                    require_esp32=bool(params["require_esp32"]),
                    firmware_reset_grace_s=float(params["firmware_reset_grace_s"]),
                )
                safety_cfg.validate()
            except (KeyError, TypeError, ValueError) as exc:
                errors.append(f"{filename}: {exc}")
        elif filename in ("teensy_bridge.yaml", "esp32_bridge.yaml") and params:
            if not str(params.get("port", "")).strip():
                errors.append(f"{filename}: port must be set")
            for key in ("baudrate",):
                try:
                    if int(params[key]) <= 0:
                        errors.append(f"{filename}: {key} must be > 0")
                except (KeyError, TypeError, ValueError):
                    errors.append(f"{filename}: {key} must be an integer > 0")
            for key in ("command_rate_hz", "heartbeat_rate_hz", "read_rate_hz", "status_timeout_s"):
                if key in params:
                    _expect_number(errors, f"{filename}: {key}", params[key])
        elif filename == "robot_state.yaml" and params:
            enabled = bool(params.get("battery_enabled", False))
            if enabled:
                if params.get("battery_source") != "sysfs":
                    errors.append(f"{filename}: battery_source must be 'sysfs' when battery_enabled is true")
                sysfs_path = str(params.get("battery_sysfs_path", ""))
                if not sysfs_path or not (Path(sysfs_path) / "voltage_now").is_file():
                    errors.append(
                        f"{filename}: battery_enabled=true but {sysfs_path}/voltage_now does not exist"
                    )

    camera_dir = config_path / "cameras"
    try:
        cameras = load_camera_configs(str(camera_dir))
        if not cameras:
            errors.append("cameras: at least one camera profile is required")
        expected_ids = {"front", "rear"}
        got_ids = {camera.id for camera in cameras}
        missing = expected_ids - got_ids
        if missing:
            errors.append(f"cameras: missing camera profile(s) for: {sorted(missing)}")
    except CameraConfigError as exc:
        errors.append(f"cameras: {exc}")

    _validate_network(config_path / "network.yaml", errors)

    if errors:
        raise ConfigValidationError("Rover configuration validation failed:\n  - " + "\n  - ".join(errors))
    return loaded
