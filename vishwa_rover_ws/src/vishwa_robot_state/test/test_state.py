from pathlib import Path

from vishwa_robot_state.battery import read_sysfs_battery
from vishwa_robot_state.status import derive_rover_state


def test_battery_sysfs_read(tmp_path):
    (tmp_path / "voltage_now").write_text("24800000\n")
    (tmp_path / "current_now").write_text("-1500000\n")
    (tmp_path / "capacity").write_text("73\n")
    (tmp_path / "status").write_text("Discharging\n")
    reading = read_sysfs_battery(str(tmp_path))
    assert reading.valid
    assert reading.voltage_v == 24.8
    assert reading.current_a == -1.5
    assert reading.percentage == 73.0
    assert reading.charging is False


def test_battery_charging_and_optional_fields(tmp_path):
    (tmp_path / "voltage_now").write_text("12600000\n")
    (tmp_path / "status").write_text("Charging\n")
    reading = read_sysfs_battery(str(tmp_path))
    assert reading.valid and reading.charging is True
    assert reading.percentage == -1.0  # capacity missing: unknown, never fabricated
    assert reading.current_a == 0.0


def test_battery_missing_or_invalid_is_not_valid(tmp_path):
    reading = read_sysfs_battery(str(tmp_path))
    assert not reading.valid and reading.voltage_v == 0.0
    (tmp_path / "voltage_now").write_text("0\n")
    assert not read_sysfs_battery(str(tmp_path)).valid
    (tmp_path / "voltage_now").write_text("garbage\n")
    assert not read_sysfs_battery(str(tmp_path)).valid


def test_derive_state_precedence():
    base = dict(
        safety_known=True,
        estop_latched=False,
        estop_active=False,
        hardware_ok=True,
        base_link_ok=True,
        motion_allowed=True,
        driving=False,
    )
    assert derive_rover_state(**base) == "READY"
    assert derive_rover_state(**{**base, "driving": True}) == "DRIVING"
    assert derive_rover_state(**{**base, "base_link_ok": False}) == "WAITING_FOR_BASE"
    assert derive_rover_state(**{**base, "hardware_ok": False}) == "HARDWARE_LINKS_DOWN"
    assert derive_rover_state(**{**base, "motion_allowed": False}) == "SAFE_STOP"
    assert derive_rover_state(**{**base, "safety_known": False}) == "SAFETY_UNKNOWN"
    assert derive_rover_state(**{**base, "estop_active": True}) == "ESTOP_ACTIVE"
    assert derive_rover_state(**{**base, "estop_latched": True, "estop_active": False}) == "ESTOP_LATCHED"
    assert derive_rover_state(**{**base, "estop_latched": True, "safety_known": False}) == "ESTOP_LATCHED"
