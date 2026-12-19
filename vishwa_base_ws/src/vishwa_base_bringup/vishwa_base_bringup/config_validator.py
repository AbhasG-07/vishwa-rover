"""Configuration validation for the VISHWA base-station workspace."""

from __future__ import annotations

import ipaddress
from pathlib import Path
from typing import Dict, List

import yaml

from vishwa_common.cameras import CameraConfigError, load_camera_configs
from vishwa_teleop.core import TeleopConfig
from vishwa_teleop.joystick_core import JoystickConfig, JoystickConfigError

REQUIRED_NODE_FILES = {
    "teleop.yaml": "teleop_node",
    "joystick.yaml": "joystick_node",
    "dashboard.yaml": "dashboard_node",
    "camera_viewer.yaml": "camera_viewer_node",
    "diagnostics.yaml": "diagnostics_node",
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


def _tuple(params: dict, key: str) -> tuple:
    value = params.get(key, [])
    if isinstance(value, str):
        value = [value]
    return tuple(str(v) for v in value)


def _as_teleop_config(p: dict) -> TeleopConfig:
    return TeleopConfig(
        normal_linear_speed_mps=float(p["normal_linear_speed_mps"]),
        normal_angular_speed_radps=float(p["normal_angular_speed_radps"]),
        slow_linear_speed_mps=float(p["slow_linear_speed_mps"]),
        slow_angular_speed_radps=float(p["slow_angular_speed_radps"]),
        rotate_angular_speed_radps=float(p["rotate_angular_speed_radps"]),
        slow_rotate_angular_speed_radps=float(p["slow_rotate_angular_speed_radps"]),
        pump_startup_grace_s=float(p["pump_startup_grace_s"]),
        deadman_timeout_s=float(p["deadman_timeout_s"]),
        terminal_pulse_s=float(p["terminal_pulse_s"]),
        terminal_stop_override_s=float(p["terminal_stop_override_s"]),
        terminal_repeat_guard_s=float(p["terminal_repeat_guard_s"]),
        reset_confirm_window_s=float(p["reset_confirm_window_s"]),
        keymap_forward=_tuple(p, "keymap_forward"),
        keymap_reverse=_tuple(p, "keymap_reverse"),
        keymap_turn_left=_tuple(p, "keymap_turn_left"),
        keymap_turn_right=_tuple(p, "keymap_turn_right"),
        keymap_rotate_ccw=_tuple(p, "keymap_rotate_ccw"),
        keymap_rotate_cw=_tuple(p, "keymap_rotate_cw"),
        keymap_stop=_tuple(p, "keymap_stop"),
        keymap_exit=_tuple(p, "keymap_exit"),
        keymap_pump_toggle=_tuple(p, "keymap_pump_toggle"),
        keymap_all_pumps_off=_tuple(p, "keymap_all_pumps_off"),
        keymap_servo_presets=_tuple(p, "keymap_servo_presets"),
        keymap_reset_science=_tuple(p, "keymap_reset_science"),
    )



def _int_tuple(params: dict, key: str) -> tuple:
    value = params.get(key, [])
    if isinstance(value, (int, float, str)):
        value = [value]
    return tuple(int(v) for v in value)


def _as_joystick_config(p: dict) -> JoystickConfig:
    return JoystickConfig(
        axis_throttle=int(p["axis_throttle"]),
        axis_steer=int(p["axis_steer"]),
        axis_throttle_invert=bool(p["axis_throttle_invert"]),
        axis_steer_invert=bool(p["axis_steer_invert"]),
        stick_deadzone=float(p["stick_deadzone"]),
        stick_expo=float(p["stick_expo"]),
        max_linear_speed_mps=float(p["max_linear_speed_mps"]),
        max_angular_speed_radps=float(p["max_angular_speed_radps"]),
        deadman_buttons=_int_tuple(p, "deadman_buttons"),
        stop_button=int(p["stop_button"]),
        estop_button=int(p["estop_button"]),
        apply_servo_button=int(p["apply_servo_button"]),
        all_pumps_off_buttons=_int_tuple(p, "all_pumps_off_buttons"),
        reset_science_button=int(p["reset_science_button"]),
        science_modifier_button=int(p["science_modifier_button"]),
        dpad_axis_x=int(p["dpad_axis_x"]),
        dpad_axis_y=int(p["dpad_axis_y"]),
        dpad_threshold=float(p["dpad_threshold"]),
        pump_dpad_pumps=_int_tuple(p, "pump_dpad_pumps"),
        pump_toggle_buttons=_int_tuple(p, "pump_toggle_buttons"),
        pump_toggle_ids=_int_tuple(p, "pump_toggle_ids"),
        pump_startup_grace_s=float(p["pump_startup_grace_s"]),
        reset_confirm_window_s=float(p["reset_confirm_window_s"]),
    )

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
            errors.append("network.ros_domain_id must be 0..232")
    except (KeyError, TypeError, ValueError):
        errors.append("network.ros_domain_id must be an integer")
    if net.get("rmw_implementation") != "rmw_fastrtps_cpp":
        errors.append("network.rmw_implementation must be 'rmw_fastrtps_cpp'")
    if bool(net.get("ros_localhost_only", False)):
        errors.append("network.ros_localhost_only must be false")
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
            errors.append(f"network.{side}.interface must be set (placeholder name OK before VERIFIED)")
    disc = net.get("discovery")
    if not isinstance(disc, dict) or disc.get("mode") != "discovery_server":
        errors.append("network.discovery.mode must be 'discovery_server'")
    else:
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
        parts = str(disc.get("server_guid_prefix", "")).split(".")
        if len(parts) != 12 or any(len(p) != 2 for p in parts):
            errors.append("network.discovery.server_guid_prefix must contain 12 dot-separated hex bytes")
    cameras = net.get("cameras")
    if not isinstance(cameras, dict) or not {"front", "rear"} <= set(cameras):
        errors.append("network.cameras must define front and rear IP addresses")


def validate_config_dir(config_dir: str, allow_unverified: bool = False) -> Dict[str, dict]:
    config_path = Path(config_dir)
    errors: List[str] = []
    if not config_path.is_dir():
        raise ConfigValidationError(f"configuration directory not found: {config_dir}")
    metadata = _load_yaml(config_path / "metadata.yaml")
    status = str(metadata.get("config_status", "UNKNOWN"))
    if status != "VERIFIED" and not allow_unverified:
        errors.append(
            f"config_status is '{status}', not 'VERIFIED'. Verify camera RTSP paths/credentials, "
            "network interface and speeds, set metadata.yaml config_status: VERIFIED, or explicitly "
            "pass allow_unverified_config:=true for bench/software-only testing."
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
        if filename == "teleop.yaml" and params:
            try:
                _as_teleop_config(params).validate()
            except (KeyError, TypeError, ValueError) as exc:
                errors.append(f"{filename}: {exc}")
            if str(params.get("backend", "auto")).lower() not in ("auto", "pygame", "terminal"):
                errors.append(f"{filename}: backend must be auto, pygame or terminal")
            for key in (
                "command_rate_hz",
                "heartbeat_rate_hz",
                "ui_rate_hz",
                "pump_feedback_timeout_s",
                "rover_status_timeout_s",
                "estop_message_timeout_s",
            ):
                try:
                    if float(params[key]) <= 0.0:
                        errors.append(f"{filename}: {key} must be > 0")
                except (KeyError, TypeError, ValueError):
                    errors.append(f"{filename}: {key} must be a number > 0")
        elif filename == "joystick.yaml" and params:
            try:
                _as_joystick_config(params).validate()
            except (JoystickConfigError, KeyError, TypeError, ValueError) as exc:
                errors.append(f"{filename}: {exc}")
            for key in (
                "reconnect_interval_s",
                "command_rate_hz",
                "heartbeat_rate_hz",
                "ui_rate_hz",
                "estop_message_timeout_s",
                "pump_feedback_timeout_s",
                "rover_status_timeout_s",
            ):
                try:
                    if float(params[key]) <= 0.0:
                        errors.append(f"{filename}: {key} must be > 0")
                except (KeyError, TypeError, ValueError):
                    errors.append(f"{filename}: {key} must be a number > 0")
            for key in ("device", "device_fallback"):
                if not str(params.get(key, "")).strip():
                    errors.append(f"{filename}: {key} must be set")
        elif filename == "camera_viewer.yaml" and params:
            if str(params.get("backend", "auto")).lower() not in ("auto", "ffplay", "gstreamer", "none"):
                errors.append(f"{filename}: backend must be auto, ffplay, gstreamer or none")
            for key in ("restart_delay_s", "camera_status_timeout_s", "supervise_rate_hz"):
                try:
                    if float(params[key]) <= 0.0:
                        errors.append(f"{filename}: {key} must be > 0")
                except (KeyError, TypeError, ValueError):
                    errors.append(f"{filename}: {key} must be a number > 0")
        elif filename == "dashboard.yaml" and params:
            for key in ("log_period_s", "stale_timeout_s", "ui_rate_hz"):
                try:
                    if float(params[key]) <= 0.0:
                        errors.append(f"{filename}: {key} must be > 0")
                except (KeyError, TypeError, ValueError):
                    errors.append(f"{filename}: {key} must be a number > 0")
        elif filename == "diagnostics.yaml" and params:
            for key in (
                "publish_rate_hz",
                "ping_interval_s",
                "ping_timeout_s",
                "warn_latency_ms",
                "error_latency_ms",
                "rover_heartbeat_timeout_s",
                "rover_status_timeout_s",
                "camera_status_timeout_s",
            ):
                try:
                    if float(params[key]) <= 0.0:
                        errors.append(f"{filename}: {key} must be > 0")
                except (KeyError, TypeError, ValueError):
                    errors.append(f"{filename}: {key} must be a number > 0")
            try:
                if int(params["history_size"]) <= 0:
                    errors.append(f"{filename}: history_size must be > 0")
            except (KeyError, TypeError, ValueError):
                errors.append(f"{filename}: history_size must be an integer > 0")
            if not str(params.get("rover_host", "")).strip():
                errors.append(f"{filename}: rover_host must be set")

    try:
        configs = load_camera_configs(str(config_path / "cameras"))
        ids = {c.id for c in configs}
        for required in ("front", "rear"):
            if required not in ids:
                errors.append(f"cameras: missing camera profile '{required}'")
        for camera in configs:
            if camera.enabled and (not camera.rtsp_path or "PLACEHOLDER" in camera.rtsp_path):
                # Only an error once the operator claims the config is VERIFIED.
                if status == "VERIFIED":
                    errors.append(f"cameras/{camera.id}.yaml: rtsp_path is still a placeholder")
    except CameraConfigError as exc:
        errors.append(f"cameras: {exc}")
    _validate_network(config_path / "network.yaml", errors)
    if errors:
        raise ConfigValidationError("Base configuration validation failed:\n  - " + "\n  - ".join(errors))
    return loaded
