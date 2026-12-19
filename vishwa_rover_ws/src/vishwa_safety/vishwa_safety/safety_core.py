"""Pure-Python safety state machine (no ROS dependency, fully unit-testable)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

TEENSY_FAULT_STATES = {2: "WATCHDOG_LATCHED", 3: "ESTOP_LATCHED", 4: "DRIVER_FAULT"}


@dataclass(frozen=True)
class SafetyConfig:
    base_heartbeat_timeout_s: float = 0.6
    cmd_vel_timeout_s: float = 0.3
    teensy_status_timeout_s: float = 0.6
    teensy_feedback_timeout_s: float = 0.6
    esp32_status_timeout_s: float = 1.0
    motor_controller_timeout_s: float = 0.5
    require_base_heartbeat: bool = True
    require_esp32: bool = True
    firmware_reset_grace_s: float = 1.0

    def validate(self) -> None:
        for name in (
            "base_heartbeat_timeout_s",
            "cmd_vel_timeout_s",
            "teensy_status_timeout_s",
            "teensy_feedback_timeout_s",
            "esp32_status_timeout_s",
            "motor_controller_timeout_s",
            "firmware_reset_grace_s",
        ):
            if getattr(self, name) <= 0.0:
                raise ValueError(f"{name} must be > 0")


class SafetyCore:
    """Latches unsafe conditions and exposes the current motion gate.

    A link loss latches only after that link was previously healthy, so startup
    with missing hardware keeps motion disabled (``motion_allowed == False``)
    without creating an endless reset loop. Firmware-reported latch states and
    explicit remote E-stop requests latch immediately.
    """

    def __init__(self, config: SafetyConfig) -> None:
        config.validate()
        self.cfg = config
        self.latched = False
        self.source = ""
        self.reason = ""
        self.latch_count = 0
        self._last_base_hb: Optional[float] = None
        self._last_cmd_vel: Optional[float] = None
        self._last_teensy_status: Optional[float] = None
        self._last_teensy_feedback: Optional[float] = None
        self._last_esp32: Optional[float] = None
        self._last_motor_controller: Optional[float] = None
        self._teensy_state: Optional[int] = None
        self._teensy_fault_mask: int = 0
        self._esp32_estop = False
        self._esp32_watchdog = False
        self._seen_base_hb = False
        self._seen_teensy = False
        self._seen_esp32 = False
        self._seen_motor_controller = False
        self._was_base_ok = False
        self._was_teensy_ok = False
        self._was_esp32_ok = False
        self._was_motor_controller_ok = False
        self._reset_grace_until = float("-inf")

    # ------------------------------------------------------------------ inputs
    def _latch(self, source: str, reason: str, now: float) -> None:
        if self.latched:
            return
        self.latched = True
        self.source = source
        self.reason = reason
        self.latch_count += 1
        self._latch_time = now

    def request_estop(self, source: str, reason: str, now: float) -> None:
        self._latch(source or "unknown", reason or "emergency stop requested", now)

    def note_base_heartbeat(self, now: float) -> None:
        self._last_base_hb = now
        self._seen_base_hb = True

    def note_cmd_vel(self, now: float) -> None:
        self._last_cmd_vel = now

    def note_motor_controller(self, now: float) -> None:
        self._last_motor_controller = now
        self._seen_motor_controller = True

    def note_teensy_status(self, now: float, state: int, fault_mask: int = 0) -> None:
        self._last_teensy_status = now
        self._teensy_state = int(state)
        self._teensy_fault_mask = int(fault_mask)
        self._seen_teensy = True

    def note_teensy_feedback(self, now: float) -> None:
        self._last_teensy_feedback = now
        # Feedback arriving also proves the Teensy link is alive even if a
        # status frame is momentarily delayed.
        if self._last_teensy_status is None or now > self._last_teensy_status:
            self._last_teensy_status = now
            self._seen_teensy = True

    def note_esp32_alive(self, now: float) -> None:
        self._last_esp32 = now
        self._seen_esp32 = True

    def note_esp32_status(self, now: float, estop_latched: bool, watchdog_latched: bool) -> None:
        self.note_esp32_alive(now)
        self._esp32_estop = bool(estop_latched)
        self._esp32_watchdog = bool(watchdog_latched)

    # ------------------------------------------------------------------ evaluation
    def update(self, now: float) -> dict:
        cfg = self.cfg
        hb_fresh = self._last_base_hb is not None and (now - self._last_base_hb) <= cfg.base_heartbeat_timeout_s
        cmd_vel_fresh = self._last_cmd_vel is not None and (now - self._last_cmd_vel) <= cfg.cmd_vel_timeout_s
        teensy_status_fresh = (
            self._last_teensy_status is not None
            and (now - self._last_teensy_status) <= cfg.teensy_status_timeout_s
        )
        teensy_feedback_fresh = (
            self._last_teensy_feedback is not None
            and (now - self._last_teensy_feedback) <= cfg.teensy_feedback_timeout_s
        )
        teensy_ok = teensy_status_fresh and teensy_feedback_fresh
        esp32_ok = (not cfg.require_esp32) or (
            self._last_esp32 is not None and (now - self._last_esp32) <= cfg.esp32_status_timeout_s
        )
        motor_ok = (
            self._last_motor_controller is not None
            and (now - self._last_motor_controller) <= cfg.motor_controller_timeout_s
        )
        base_ok = hb_fresh if cfg.require_base_heartbeat else True
        hardware_ok = teensy_ok and esp32_ok and motor_ok

        # Link-loss latches after a previously healthy link stops reporting.
        if cfg.require_base_heartbeat and self._seen_base_hb and self._was_base_ok and not hb_fresh:
            self._latch("base_link_loss", "base teleoperation heartbeat timed out", now)
        if self._seen_teensy and self._was_teensy_ok and not teensy_ok:
            self._latch("teensy_link_loss", "Teensy serial telemetry timed out", now)
        if cfg.require_esp32 and self._seen_esp32 and self._was_esp32_ok and not esp32_ok:
            self._latch("esp32_link_loss", "ESP32 science telemetry timed out", now)
        if self._seen_motor_controller and self._was_motor_controller_ok and not motor_ok:
            self._latch("motor_controller_loss", "motor_controller wheel commands timed out", now)

        # Firmware-reported latches are authoritative and latch immediately.
        # Just after an explicit reset, tolerate stale pre-reset fault frames
        # while the bridges deliver RESET_FAULT and the firmware acknowledges.
        in_reset_grace = now < self._reset_grace_until
        if not in_reset_grace and teensy_status_fresh and self._teensy_state in TEENSY_FAULT_STATES:
            self._latch(
                "teensy",
                f"Teensy controller state {TEENSY_FAULT_STATES[self._teensy_state]}",
                now,
            )
        if not in_reset_grace and esp32_ok and (self._esp32_estop or self._esp32_watchdog):
            detail = []
            if self._esp32_estop:
                detail.append("ESTOP_LATCHED")
            if self._esp32_watchdog:
                detail.append("WATCHDOG_LATCHED")
            self._latch("esp32", "ESP32 science controller state " + "+".join(detail), now)

        self._was_base_ok = hb_fresh
        self._was_teensy_ok = teensy_ok
        self._was_esp32_ok = esp32_ok
        self._was_motor_controller_ok = motor_ok

        motion_allowed = bool(not self.latched and hardware_ok and base_ok)
        return {
            "estop_active": bool(self.latched),
            "estop_latched": bool(self.latched),
            "estop_source": self.source,
            "estop_reason": self.reason,
            "base_link_ok": bool(base_ok),
            "heartbeat_fresh": bool(hb_fresh),
            "cmd_vel_fresh": bool(cmd_vel_fresh),
            "teensy_link_ok": bool(teensy_ok),
            "esp32_link_ok": bool(esp32_ok),
            "motor_controller_ok": bool(motor_ok),
            "hardware_ok": bool(hardware_ok),
            "motion_allowed": motion_allowed,
        }

    def reset(self, now: float) -> Tuple[bool, str]:
        """Explicit reset. Only clears the Pi-side latch after freshness checks.

        Firmware latches are cleared by the bridges after they observe the
        latched->released transition. If a physical condition or firmware fault
        persists, the next status re-latches immediately.
        """
        if not self.latched:
            return False, "Emergency stop is not latched; nothing to reset."
        snap = self.update(now)
        missing = []
        if not snap["base_link_ok"]:
            missing.append("base heartbeat")
        if not snap["teensy_link_ok"]:
            missing.append("Teensy telemetry")
        if self.cfg.require_esp32 and not snap["esp32_link_ok"]:
            missing.append("ESP32 telemetry")
        if not snap["motor_controller_ok"]:
            missing.append("motor_controller wheel commands")
        if missing:
            return False, "Reset refused: not fresh: " + ", ".join(missing)
        self.latched = False
        self.source = ""
        self.reason = ""
        self._reset_grace_until = now + self.cfg.firmware_reset_grace_s
        # Re-arm edge detection so stale flags do not immediately re-latch.
        self._was_base_ok = snap["heartbeat_fresh"]
        self._was_teensy_ok = snap["teensy_link_ok"]
        self._was_esp32_ok = snap["esp32_link_ok"]
        self._was_motor_controller_ok = snap["motor_controller_ok"]
        return True, (
            "Latch cleared. Bridges are sending RESET_FAULT; motion remains gated until hardware "
            "reports healthy and no physical emergency stop/fault is active."
        )
