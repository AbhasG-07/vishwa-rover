"""QoS profiles loaded from ``config/qos_profiles.yaml``.

All VISHWA ROS nodes obtain their QoS from this package so that the effective
settings always match the documented YAML file.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import Dict, Optional

import yaml

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

_RELIABILITY = {
    "reliable": ReliabilityPolicy.RELIABLE,
    "best_effort": ReliabilityPolicy.BEST_EFFORT,
}
_DURABILITY = {
    "volatile": DurabilityPolicy.VOLATILE,
    "transient_local": DurabilityPolicy.TRANSIENT_LOCAL,
}
_HISTORY = {
    "keep_last": HistoryPolicy.KEEP_LAST,
    "keep_all": HistoryPolicy.KEEP_ALL,
}

_QOS_FILE_NAME = "qos_profiles.yaml"


def _candidate_paths() -> list:
    paths = []
    try:
        from ament_index_python.packages import get_package_share_directory

        paths.append(
            Path(get_package_share_directory("vishwa_common")) / "config" / _QOS_FILE_NAME
        )
    except Exception:  # pragma: no cover - only used before installation
        pass
    # Source-tree fallback for unit tests run without an installed workspace.
    paths.append(Path(__file__).resolve().parent.parent / "config" / _QOS_FILE_NAME)
    return paths


def qos_file_path() -> Path:
    for path in _candidate_paths():
        if path.is_file():
            return path
    raise FileNotFoundError(
        f"{_QOS_FILE_NAME} not found; looked in: {[str(p) for p in _candidate_paths()]}"
    )


@lru_cache(maxsize=1)
def _load_profiles() -> Dict[str, dict]:
    with qos_file_path().open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)
    if not isinstance(document, dict) or not isinstance(document.get("profiles"), dict):
        raise ValueError(f"{qos_file_path()} must contain a top-level 'profiles' mapping")
    return document["profiles"]


def profile_names() -> list:
    return sorted(_load_profiles().keys())


def qos_spec(name: str) -> dict:
    profiles = _load_profiles()
    if name not in profiles:
        raise KeyError(f"Unknown QoS profile '{name}'. Available: {sorted(profiles)}")
    spec = profiles[name]
    return {
        "reliability": str(spec["reliability"]).lower(),
        "durability": str(spec["durability"]).lower(),
        "history": str(spec.get("history", "keep_last")).lower(),
        "depth": int(spec.get("depth", 5)),
    }


def qos_profile(name: str, depth: Optional[int] = None) -> QoSProfile:
    """Return an rclpy QoSProfile for a named profile.

    ``depth`` overrides the YAML depth for that endpoint only.
    """
    spec = qos_spec(name)
    try:
        reliability = _RELIABILITY[spec["reliability"]]
        durability = _DURABILITY[spec["durability"]]
        history = _HISTORY[spec["history"]]
    except KeyError as exc:
        raise ValueError(f"Invalid QoS setting in profile '{name}': {exc}") from exc
    return QoSProfile(
        history=history,
        depth=int(depth if depth is not None else spec["depth"]),
        reliability=reliability,
        durability=durability,
    )
