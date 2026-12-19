"""Camera stream configuration loader shared by rover camera status and base viewer."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional
from urllib.parse import quote, urlsplit


class CameraConfigError(ValueError):
    pass


@dataclass(frozen=True)
class CameraConfig:
    id: str
    name: str
    enabled: bool
    host: str
    rtsp_port: int
    rtsp_path: str
    rtsp_transport: str
    username_env: str
    password_env: str
    codec: str
    width: int
    height: int
    fps: int
    bitrate_kbps: int
    gop: int
    profile: str
    window_width: int = 960
    window_height: int = 540
    window_x: int = 40
    window_y: int = 40

    @classmethod
    def from_mapping(cls, data: dict) -> "CameraConfig":
        if not isinstance(data, dict):
            raise CameraConfigError("camera entry must be a mapping")
        try:
            cfg = cls(
                id=str(data["id"]).strip(),
                name=str(data.get("name", data["id"])),
                enabled=bool(data.get("enabled", True)),
                host=str(data["host"]).strip(),
                rtsp_port=int(data.get("rtsp_port", 554)),
                rtsp_path=str(data.get("rtsp_path", "/")),
                rtsp_transport=str(data.get("rtsp_transport", "tcp")).lower(),
                username_env=str(data.get("username_env", "") or ""),
                password_env=str(data.get("password_env", "") or ""),
                codec=str(data.get("codec", "H.264")),
                width=int(data.get("width", 1280)),
                height=int(data.get("height", 720)),
                fps=int(data.get("fps", 20)),
                bitrate_kbps=int(data.get("bitrate_kbps", 2000)),
                gop=int(data.get("gop", 40)),
                profile=str(data.get("profile", "main")),
                window_width=int(data.get("window_width", 960)),
                window_height=int(data.get("window_height", 540)),
                window_x=int(data.get("window_x", 40)),
                window_y=int(data.get("window_y", 40)),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise CameraConfigError(f"invalid camera configuration: {exc}") from exc
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if not self.id or not all(c.isalnum() or c == "_" for c in self.id):
            raise CameraConfigError(f"camera id '{self.id}' must contain only letters, digits and underscore")
        if not self.host:
            raise CameraConfigError(f"camera '{self.id}': host is empty")
        if not 1 <= self.rtsp_port <= 65535:
            raise CameraConfigError(f"camera '{self.id}': rtsp_port must be 1..65535")
        if not self.rtsp_path.startswith("/"):
            raise CameraConfigError(f"camera '{self.id}': rtsp_path must start with '/'")
        if self.rtsp_transport not in ("tcp", "udp"):
            raise CameraConfigError(f"camera '{self.id}': rtsp_transport must be 'tcp' or 'udp'")
        for name in ("width", "height", "fps", "bitrate_kbps", "gop", "window_width", "window_height"):
            if getattr(self, name) <= 0:
                raise CameraConfigError(f"camera '{self.id}': {name} must be > 0")
        if self.codec.upper().replace(".", "").replace("-", "") not in ("H264", "H265", "HEVC"):
            raise CameraConfigError(f"camera '{self.id}': unsupported codec '{self.codec}'")
        for env_name in (self.username_env, self.password_env):
            if env_name and not all(c.isalnum() or c == "_" for c in env_name):
                raise CameraConfigError(f"camera '{self.id}': invalid environment variable name '{env_name}'")

    def masked_url(self) -> str:
        return f"rtsp://{self.host}:{self.rtsp_port}{self.rtsp_path}"

    def rtsp_url(self) -> str:
        """Build the real URL from optional credential environment variables.

        Never log the returned string: it may contain a password.
        """
        user = os.environ.get(self.username_env, "") if self.username_env else ""
        password = os.environ.get(self.password_env, "") if self.password_env else ""
        auth = ""
        if user:
            auth = quote(user, safe="")
            if self.password_env:
                auth += ":" + quote(password, safe="")
            auth += "@"
        return f"rtsp://{auth}{self.host}:{self.rtsp_port}{self.rtsp_path}"


def load_camera_configs(directory: str) -> List[CameraConfig]:
    path = Path(directory)
    if not path.is_dir():
        raise CameraConfigError(f"camera configuration directory not found: {directory}")
    configs: List[CameraConfig] = []
    seen = set()
    import yaml

    files = sorted(list(path.glob("*.yaml")) + list(path.glob("*.yml")))
    if not files:
        raise CameraConfigError(f"no camera YAML files found in {directory}")
    for file_path in files:
        try:
            with file_path.open("r", encoding="utf-8") as handle:
                document = yaml.safe_load(handle)
        except (OSError, yaml.YAMLError) as exc:
            raise CameraConfigError(f"{file_path}: cannot load YAML: {exc}") from exc
        if not isinstance(document, dict) or "camera" not in document:
            raise CameraConfigError(f"{file_path}: expected a top-level 'camera' mapping")
        cfg = CameraConfig.from_mapping(document["camera"])
        if cfg.id in seen:
            raise CameraConfigError(f"{file_path}: duplicate camera id '{cfg.id}'")
        seen.add(cfg.id)
        configs.append(cfg)
    return configs
