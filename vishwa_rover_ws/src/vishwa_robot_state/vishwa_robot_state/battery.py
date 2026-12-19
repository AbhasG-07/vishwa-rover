"""Optional Linux power_supply (sysfs) battery reader.

The Raspberry Pi has no built-in battery ADC. This reader is only activated
when ``battery_enabled`` is true and a real battery/UPS HAT exposes standard
``/sys/class/power_supply/<name>/{voltage_now,current_now,capacity,status}``
files. No synthetic voltage is ever published.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional


@dataclass(frozen=True)
class BatteryReading:
    valid: bool
    voltage_v: float = 0.0
    current_a: float = 0.0
    percentage: float = -1.0
    charging: bool = False
    error: str = ""


def _read_int(path: Path) -> Optional[float]:
    try:
        text = path.read_text(encoding="ascii").strip()
        return float(text)
    except (OSError, ValueError):
        return None


def read_sysfs_battery(directory: str, charging_values: Iterable[str] = ("Charging", "Full")) -> BatteryReading:
    base = Path(directory)
    microvolts = _read_int(base / "voltage_now")
    if microvolts is None or microvolts <= 0.0:
        return BatteryReading(valid=False, error=f"cannot read positive voltage_now from {base}")
    voltage_v = microvolts / 1_000_000.0
    microamps = _read_int(base / "current_now")
    current_a = (microamps / 1_000_000.0) if microamps is not None else 0.0
    capacity = _read_int(base / "capacity")
    percentage = capacity if capacity is not None and 0.0 <= capacity <= 100.0 else -1.0
    status = ""
    try:
        status = (base / "status").read_text(encoding="ascii").strip()
    except OSError:
        status = ""
    charging = status in set(charging_values)
    return BatteryReading(
        valid=True,
        voltage_v=voltage_v,
        current_a=current_a,
        percentage=percentage,
        charging=charging,
    )
