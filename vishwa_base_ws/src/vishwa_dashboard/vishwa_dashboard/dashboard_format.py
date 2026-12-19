"""Pure formatting helpers for the VISHWA dashboard."""

from __future__ import annotations

from typing import List, Optional

from vishwa_interfaces.msg import EmergencyStop, RoverStatus, SciencePumpStatus

_ESTOP_UNKNOWN = object()


def _fresh(age: Optional[float], timeout: float) -> bool:
    return age is not None and age <= timeout


def build_dashboard_lines(
    rover: Optional[RoverStatus],
    rover_age: Optional[float],
    estop: Optional[EmergencyStop],
    estop_age: Optional[float],
    pump: Optional[SciencePumpStatus],
    pump_age: Optional[float],
    stale_timeout_s: float = 1.5,
    diagnostics: Optional[List[str]] = None,
) -> List[str]:
    lines: List[str] = ["=" * 78, " VISHWA BASE STATION DASHBOARD", "=" * 78]
    rover_ok = rover is not None and _fresh(rover_age, stale_timeout_s)
    if rover_ok and rover is not None:
        lines.append(
            f" ROVER     state={rover.state}   motion_allowed={'YES' if rover.motion_allowed else 'NO'}   "
            f"motors_enabled={'YES' if rover.motors_enabled else 'NO'}"
        )
        lines.append(
            f" LINKS     base={'OK' if rover.base_link_ok else 'DOWN'}   "
            f"teensy={'OK' if rover.teensy_link_ok else 'DOWN'}   "
            f"esp32={'OK' if rover.esp32_link_ok else 'DOWN'}   "
            f"motor_ctrl_state={rover.motor_state_name}"
        )
    else:
        lines.append(" ROVER     OFFLINE / STALE (no fresh /rover/status)")
        lines.append(" LINKS     base=UNKNOWN   teensy=UNKNOWN   esp32=UNKNOWN")
    if estop is not None and _fresh(estop_age, stale_timeout_s):
        estop_text = "LATCHED" if estop.latched else ("ACTIVE" if estop.active else "CLEAR")
        lines.append(
            f" E-STOP    {estop_text}   source={estop.source or '-'}   reason={estop.reason or '-'}"
        )
    else:
        lines.append(" E-STOP    UNKNOWN / STALE")
    lines.append("")
    if rover_ok and rover is not None:
        lines.append(" MOTOR RPM [FL ML RL FR MR RR]: " + " ".join(f"{r:7.1f}" for r in rover.wheel_rpm))
        lines.append(" SERVO DEG [S1 S2 S3]:         " + " ".join(f"{a:7.1f}" for a in rover.servo_angle_deg))
        lines.append(f" MOTOR FAULTS mask=0x{rover.motor_fault_mask:02X}   PUMP FAULTS mask=0x{rover.pump_fault_mask:02X}")
        lines.append(f" CMD_VEL   linear={rover.cmd_linear_mps:+.2f} m/s   angular={rover.cmd_angular_radps:+.2f} rad/s")
        if rover.battery_valid:
            lines.append(f" BATTERY   {rover.battery_voltage:.2f} V   {rover.battery_percent:.0f}%")
        else:
            lines.append(" BATTERY   not available")
    else:
        lines.append(" MOTOR RPM n/a   SERVO DEG n/a   CMD_VEL n/a   BATTERY n/a")
    lines.append("")
    if pump is not None and _fresh(pump_age, stale_timeout_s):
        cells = []
        for i in range(5):
            if not (pump.configured_mask & (1 << i)):
                cells.append("N/C")
            else:
                cells.append("ON " if (pump.on_mask & (1 << i)) else "OFF")
        lines.append(" PUMPS [P1 P2 P3 P4 P5]: " + " ".join(cells) + "   (ESP32 relay output state)")
        lines.append(f" ESP32     state={pump.esp32_state}   estop_latched={pump.estop_latched}   watchdog_latched={pump.watchdog_latched}")
    else:
        lines.append(" PUMPS [P1 P2 P3 P4 P5]: feedback stale/unavailable")
    if diagnostics:
        lines.append("-" * 78)
        for entry in diagnostics[:8]:
            lines.append(" " + entry[:76])
    lines.append("=" * 78)
    return lines


def compact_summary(rover: Optional[RoverStatus], rover_age: Optional[float], estop: Optional[EmergencyStop], estop_age: Optional[float], stale_timeout_s: float = 1.5) -> str:
    state = rover.state if (rover is not None and _fresh(rover_age, stale_timeout_s)) else "OFFLINE"
    if estop is not None and _fresh(estop_age, stale_timeout_s):
        estop_text = "LATCHED" if estop.latched else ("ACTIVE" if estop.active else "CLEAR")
    else:
        estop_text = "UNKNOWN"
    return f"state={state} estop={estop_text}"
