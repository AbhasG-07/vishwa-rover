"""Pure helper for deriving the aggregated rover state label."""

from __future__ import annotations


def derive_rover_state(
    *,
    safety_known: bool,
    estop_latched: bool,
    estop_active: bool,
    hardware_ok: bool,
    base_link_ok: bool,
    motion_allowed: bool,
    driving: bool,
) -> str:
    if estop_latched:
        return "ESTOP_LATCHED"
    if estop_active:
        return "ESTOP_ACTIVE"
    if not safety_known:
        return "SAFETY_UNKNOWN"
    if not hardware_ok:
        return "HARDWARE_LINKS_DOWN"
    if not base_link_ok:
        return "WAITING_FOR_BASE"
    if not motion_allowed:
        return "SAFE_STOP"
    if driving:
        return "DRIVING"
    return "READY"
