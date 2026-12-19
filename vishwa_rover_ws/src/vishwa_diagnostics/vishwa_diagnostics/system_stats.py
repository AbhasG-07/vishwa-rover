"""Linux system metric readers used by VISHWA diagnostics (pure functions)."""

from __future__ import annotations

import glob
import os
import shutil
from typing import Dict, Optional, Tuple


def read_cpu_times(path: str = "/proc/stat") -> Optional[Tuple[int, int]]:
    """Return (idle_all, total) jiffies from the aggregate cpu line."""
    try:
        with open(path, "r", encoding="ascii") as handle:
            first = handle.readline().strip()
    except OSError:
        return None
    parts = first.split()
    if not parts or parts[0] != "cpu" or len(parts) < 5:
        return None
    try:
        values = [int(v) for v in parts[1:]]
    except ValueError:
        return None
    idle = values[3] + (values[4] if len(values) > 4 else 0)  # idle + iowait
    total = sum(values[:8]) if len(values) >= 8 else sum(values)
    return idle, total


def cpu_percent_from_samples(previous: Optional[Tuple[int, int]], current: Optional[Tuple[int, int]]) -> Optional[float]:
    if previous is None or current is None:
        return None
    idle_delta = current[0] - previous[0]
    total_delta = current[1] - previous[1]
    if total_delta <= 0:
        return None
    busy = 100.0 * (total_delta - idle_delta) / total_delta
    return max(0.0, min(100.0, busy))


def read_memory_percent(path: str = "/proc/meminfo") -> Optional[float]:
    values: Dict[str, int] = {}
    try:
        with open(path, "r", encoding="ascii") as handle:
            for line in handle:
                parts = line.split()
                if len(parts) >= 2 and parts[1].isdigit():
                    values[parts[0].rstrip(":")] = int(parts[1])
    except OSError:
        return None
    total = values.get("MemTotal")
    if not total:
        return None
    available = values.get("MemAvailable")
    if available is None:
        available = values.get("MemFree", 0) + values.get("Buffers", 0) + values.get("Cached", 0)
    return max(0.0, min(100.0, 100.0 * (total - available) / total))


def read_temperature_c(thermal_glob: str = "/sys/class/thermal/thermal_zone*/temp") -> Optional[float]:
    for path in sorted(glob.glob(thermal_glob)):
        try:
            with open(path, "r", encoding="ascii") as handle:
                raw = float(handle.read().strip())
        except (OSError, ValueError):
            continue
        if raw > 1000.0:
            raw /= 1000.0
        if -40.0 <= raw <= 200.0:
            return raw
    return None


def read_disk_percent(path: str = "/") -> Optional[float]:
    try:
        usage = shutil.disk_usage(path)
    except OSError:
        return None
    if usage.total <= 0:
        return None
    return 100.0 * usage.used / usage.total


def read_network_counters(interface: str, sysfs_root: str = "/sys/class/net") -> Optional[Dict[str, int]]:
    base = os.path.join(sysfs_root, interface, "statistics")
    result: Dict[str, int] = {}
    try:
        for key in ("rx_bytes", "tx_bytes", "rx_errors", "tx_errors", "rx_dropped", "tx_dropped"):
            with open(os.path.join(base, key), "r", encoding="ascii") as handle:
                result[key] = int(handle.read().strip())
    except (OSError, ValueError):
        return None
    return result
