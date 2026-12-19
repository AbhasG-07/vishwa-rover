"""Backend-independent gamepad teleoperation state machine.

Default button/axis numbers target the connected Kzly Gamepad (DragonRise USB
0079:181c, 8 axes / 15 buttons) as reported by the Linux joystick API:

  axes    0 ABS_X (left X), 1 ABS_Y (left Y), 2 ABS_Z (right X), 3 ABS_RZ (right Y),
          4 ABS_GAS, 5 ABS_BRAKE, 6 ABS_HAT0X (D-pad X), 7 ABS_HAT0Y (D-pad Y)
  buttons 0 A, 1 B, 2 C, 3 X, 4 Y, 5 Z, 6 LB, 7 RB, 8 L2, 9 R2,
          10 Select, 11 Start, 12 Mode, 13 L3, 14 R3

All numbers are configurable in base config/joystick.yaml. This module has no
ROS or device dependency so the safety behaviour can be unit tested.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

from .core import (
    PUMP_ACTION_OFF,
    PUMP_ACTION_ON,
    SERVO_COMMAND_PRESET_1,
    TeleopAction,
)

AXIS_MIN = -32767
AXIS_MAX = 32767
HAT_DIRECTIONS = ("left", "right", "up", "down")


class JoystickConfigError(ValueError):
    pass


@dataclass(frozen=True)
class JoystickConfig:
    axis_throttle: int = 1
    axis_steer: int = 2
    axis_throttle_invert: bool = True
    axis_steer_invert: bool = True
    stick_deadzone: float = 0.08
    stick_expo: float = 0.30
    max_linear_speed_mps: float = 0.45
    max_angular_speed_radps: float = 0.70

    deadman_buttons: Tuple[int, ...] = (6,)       # LB
    stop_button: int = 0                          # A: stop motion immediately
    estop_button: int = 1                         # B: latched E-stop request
    apply_servo_button: int = 3                   # X: apply selected servo preset
    all_pumps_off_buttons: Tuple[int, ...] = (4, 10)  # Y or Select
    reset_science_button: int = 11                # Start, twice within window
    science_modifier_button: int = 7              # RB

    dpad_axis_x: int = 6                          # ABS_HAT0X
    dpad_axis_y: int = 7                          # ABS_HAT0Y
    dpad_threshold: float = 0.50
    # Pumps toggled by RB + D-pad (left, right, up, down). 0 disables a slot.
    pump_dpad_pumps: Tuple[int, ...] = (1, 2, 3, 4)
    # Extra RB + button combos, e.g. RB + C (button 2) toggles pump 5.
    pump_toggle_buttons: Tuple[int, ...] = (2,)
    pump_toggle_ids: Tuple[int, ...] = (5,)

    pump_startup_grace_s: float = 1.5
    reset_confirm_window_s: float = 3.0

    def validate(self) -> None:
        errors: List[str] = []
        for name in (
            "max_linear_speed_mps",
            "max_angular_speed_radps",
            "pump_startup_grace_s",
            "reset_confirm_window_s",
        ):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.0:
                errors.append(f"{name} must be a finite value > 0")
        if not 0.0 <= float(self.stick_deadzone) < 0.95:
            errors.append("stick_deadzone must be in [0, 0.95)")
        if not 0.0 <= float(self.stick_expo) <= 1.0:
            errors.append("stick_expo must be in [0, 1]")
        if not 0.10 <= float(self.dpad_threshold) <= 0.90:
            errors.append("dpad_threshold must be in [0.10, 0.90]")
        for name in ("axis_throttle", "axis_steer", "dpad_axis_x", "dpad_axis_y"):
            value = getattr(self, name)
            if not isinstance(value, int) or not 0 <= value <= 31:
                errors.append(f"{name} must be an axis number 0..31")
        if len({self.axis_throttle, self.axis_steer, self.dpad_axis_x, self.dpad_axis_y}) != 4:
            errors.append("axis_throttle, axis_steer, dpad_axis_x and dpad_axis_y must be distinct")

        if not self.deadman_buttons:
            errors.append("deadman_buttons must contain at least one button")
        dpad_pumps = tuple(int(v) for v in self.pump_dpad_pumps)
        if len(dpad_pumps) != 4:
            errors.append("pump_dpad_pumps must contain 4 values for left, right, up, down")
        else:
            for value in dpad_pumps:
                if not 0 <= value <= 5:
                    errors.append("pump_dpad_pumps entries must be 0 (disabled) or 1..5")
            active = [v for v in dpad_pumps if v]
            if len(set(active)) != len(active):
                errors.append("pump_dpad_pumps must not map two directions to the same pump")
            if any(value > 4 for value in active):
                errors.append("pump_dpad_pumps supports pumps 1..4 (use pump_toggle_buttons for pump 5)")
        if len(self.pump_toggle_buttons) != len(self.pump_toggle_ids):
            errors.append("pump_toggle_buttons and pump_toggle_ids must have equal length")
        for value in self.pump_toggle_ids:
            if not 1 <= int(value) <= 5:
                errors.append("pump_toggle_ids entries must be 1..5")

        assigned: Dict[int, str] = {}

        def claim(button: int, label: str, allow_shared: bool = False) -> None:
            if not isinstance(button, int) or not 0 <= button <= 31:
                errors.append(f"{label} button must be 0..31 (got {button!r})")
                return
            if button in assigned and not allow_shared:
                errors.append(f"button {button} is assigned to both {assigned[button]} and {label}")
            assigned.setdefault(button, label)

        for button in self.deadman_buttons:
            claim(int(button), "deadman")
        claim(self.stop_button, "stop")
        claim(self.estop_button, "estop")
        claim(self.apply_servo_button, "apply_servo")
        claim(self.reset_science_button, "reset_science")
        claim(self.science_modifier_button, "science_modifier")
        for button in self.all_pumps_off_buttons:
            claim(int(button), "all_pumps_off")
        for button, pump_id in zip(self.pump_toggle_buttons, self.pump_toggle_ids):
            # A modifier combo button may also be an otherwise unassigned button
            # (e.g. C); it must not shadow E-stop/stop/apply/reset/all-off/deadman.
            claim(int(button), f"pump_{pump_id}")
        if errors:
            raise JoystickConfigError("; ".join(errors))


class JoystickCore:
    def __init__(self, config: JoystickConfig, now: float) -> None:
        config.validate()
        self.cfg = config
        self.pump_unlock_time = now + float(config.pump_startup_grace_s)
        self._axes: Dict[int, int] = {}
        self._buttons: Dict[int, bool] = {}
        self._hat_latched: Dict[int, Optional[str]] = {}
        self._deadman_released: Set[int] = set()
        self._stop_override = False
        self._local_estop = False
        self._actions: List[TeleopAction] = []
        self._estop_request: Optional[str] = None
        self._reset_confirm_deadline: Optional[float] = None
        self.selected_servo = 1
        self.selected_preset = 1
        self.status_message = "Waiting for joystick"
        self.estop_active = False
        self.estop_latched = False
        self.pump_feedback_ok = False
        self.pump_on_mask = 0
        self.science_gate_reason = ""

    # ------------------------------------------------------------------ context/state
    def reset_inputs(self) -> None:
        """Forget all device state. Called on open, reconnect and disconnect."""
        self._axes.clear()
        self._buttons.clear()
        self._hat_latched.clear()
        self._deadman_released.clear()
        self._stop_override = False
        self._reset_confirm_deadline = None

    def reset_pump_grace(self, now: float) -> None:
        self.pump_unlock_time = now + float(self.cfg.pump_startup_grace_s)

    def set_estop(self, active: bool, latched: bool) -> None:
        self.estop_latched = bool(latched)
        self.estop_active = bool(active or latched)
        if latched:
            # The rover's latched state now represents the local button request.
            self._local_estop = False
        if self.estop_active:
            self._deadman_released.clear()
            self._stop_override = False

    def set_pump_feedback(self, on_mask: int, fresh: bool) -> None:
        self.pump_on_mask = int(on_mask) & 0x1F
        self.pump_feedback_ok = bool(fresh)

    def request_local_estop(self, reason: str) -> None:
        """Inhibit immediately until the rover reports its latched E-stop state."""
        self._local_estop = True
        self._deadman_released.clear()
        self._stop_override = False
        self._reset_confirm_deadline = None
        self.status_message = reason

    def drain_actions(self) -> List[TeleopAction]:
        actions = list(self._actions)
        self._actions.clear()
        return actions

    def take_estop_request(self) -> Optional[str]:
        request = self._estop_request
        self._estop_request = None
        return request

    @property
    def inhibited(self) -> bool:
        return bool(
            self.estop_active
            or self.estop_latched
            or self._local_estop
            or self._buttons.get(self.cfg.estop_button, False)
        )

    def _deadman_held(self) -> bool:
        return any(self._buttons.get(button, False) for button in self.cfg.deadman_buttons)

    def _deadman_ready(self) -> bool:
        return all(button in self._deadman_released for button in self.cfg.deadman_buttons)

    def _modifier_held(self) -> bool:
        return bool(self._buttons.get(self.cfg.science_modifier_button, False))

    # ------------------------------------------------------------------ device events
    @staticmethod
    def _clamp_axis(value: int) -> int:
        return max(AXIS_MIN, min(AXIS_MAX, int(value)))

    def _hat_direction(self, axis: int, value: int) -> Optional[str]:
        threshold = float(self.cfg.dpad_threshold) * AXIS_MAX
        if value <= -threshold:
            return "left" if axis == self.cfg.dpad_axis_x else "up"
        if value >= threshold:
            return "right" if axis == self.cfg.dpad_axis_x else "down"
        return None

    def axis(self, number: int, value: int, initial: bool, now: float) -> None:
        number = int(number)
        value = self._clamp_axis(value)
        self._axes[number] = value
        if number not in (self.cfg.dpad_axis_x, self.cfg.dpad_axis_y):
            return
        direction = self._hat_direction(number, value)
        previous = self._hat_latched.get(number)
        self._hat_latched[number] = direction
        if initial:
            return  # Never trigger a pump/selection change from a boot snapshot.
        if direction is not None and direction != previous:
            self._on_hat(direction, now)

    def button(self, number: int, pressed: bool, initial: bool, now: float) -> None:
        number = int(number)
        pressed = bool(pressed)
        previous = self._buttons.get(number, False)
        self._buttons[number] = pressed
        # Any release of a deadman button proves that button is up. Every
        # configured deadman button must have been observed released before
        # motion is permitted; this prevents a held-at-startup deadman from
        # arming the rover.
        if not pressed and number in self.cfg.deadman_buttons:
            self._deadman_released.add(number)
        if initial:
            return
        if pressed and not previous:
            self._on_button_press(number, now)
        elif not pressed and previous:
            self._on_button_release(number, now)

    # ------------------------------------------------------------------ actions
    def _toggle_pump(self, pump_id: int, now: float) -> None:
        if now < self.pump_unlock_time:
            self.status_message = "Pump toggles locked during startup grace period"
            return
        if self.inhibited:
            self.status_message = "Pump toggle ignored: emergency stop is active/latched"
            return
        if not self.pump_feedback_ok:
            self.status_message = "Pump toggle ignored: fresh ESP32 pump feedback required"
            return
        if self.science_gate_reason:
            self.status_message = f"Pump toggle ignored: {self.science_gate_reason}"
            return
        currently_on = bool(self.pump_on_mask & (1 << (pump_id - 1)))
        action = PUMP_ACTION_OFF if currently_on else PUMP_ACTION_ON
        self._actions.append(TeleopAction(kind="pump", pump_id=pump_id, pump_action=action))
        self.status_message = f"Pump {pump_id} {'OFF' if currently_on else 'ON'} requested (from feedback)"

    def _all_pumps_off(self) -> None:
        if self.inhibited:
            self.status_message = "All-pumps-OFF ignored by joystick: emergency stop already active/latched"
            return
        if self.science_gate_reason:
            self.status_message = f"All-pumps-OFF ignored: {self.science_gate_reason}"
            return
        self._actions.append(TeleopAction(kind="all_pumps_off"))
        self.status_message = "All pumps OFF requested"

    def _apply_servo(self) -> None:
        if self.inhibited:
            self.status_message = "Servo preset ignored: emergency stop is active/latched"
            return
        if self.science_gate_reason:
            self.status_message = f"Servo preset ignored: {self.science_gate_reason}"
            return
        command = SERVO_COMMAND_PRESET_1 + (self.selected_preset - 1)
        self._actions.append(TeleopAction(kind="servo", servo_id=self.selected_servo, command=command))
        self.status_message = (
            f"Servo {self.selected_servo} preset {self.selected_preset} requested (X)"
        )

    def _reset_science(self, now: float) -> None:
        if self.inhibited:
            self.status_message = "Science reset refused: emergency stop is active/latched"
            self._reset_confirm_deadline = None
            return
        if self._reset_confirm_deadline is not None and now <= self._reset_confirm_deadline:
            self._actions.append(TeleopAction(kind="reset_science"))
            self._reset_confirm_deadline = None
            self.status_message = "Science safe-state reset requested"
        else:
            self._reset_confirm_deadline = now + float(self.cfg.reset_confirm_window_s)
            self.status_message = "Press Start again to confirm science safe-state reset"

    def _on_hat(self, direction: str, now: float) -> None:
        if self._modifier_held():
            pumps = dict(zip(HAT_DIRECTIONS, self.cfg.pump_dpad_pumps))
            pump_id = int(pumps.get(direction, 0))
            if pump_id:
                self._toggle_pump(pump_id, now)
            else:
                self.status_message = f"RB + D-pad {direction}: no pump assigned"
            return
        # Without the modifier the D-pad only changes the pending servo preset
        # selection in the base station; it never moves the rover or sends a
        # science command until X is pressed.
        if direction == "left":
            self.selected_servo = 3 if self.selected_servo == 1 else self.selected_servo - 1
        elif direction == "right":
            self.selected_servo = 1 if self.selected_servo == 3 else self.selected_servo + 1
        elif direction == "up":
            self.selected_preset = 1 if self.selected_preset == 3 else self.selected_preset + 1
        elif direction == "down":
            self.selected_preset = 3 if self.selected_preset == 1 else self.selected_preset - 1
        self.status_message = (
            f"Selected servo {self.selected_servo} preset {self.selected_preset} (press X to apply)"
        )

    def _on_button_press(self, number: int, now: float) -> None:
        # Emergency stop and motion stop are unconditional and are evaluated
        # before any modifier combo so they can never be shadowed.
        if number == self.cfg.estop_button:
            self._local_estop = True
            self._deadman_released.clear()
            self._stop_override = False
            self._reset_confirm_deadline = None
            self._estop_request = "Emergency stop button pressed on joystick"
            self.status_message = "E-STOP requested (B); release and confirmed reset required"
            return
        if number == self.cfg.stop_button:
            self._stop_override = True
            self._deadman_released.clear()
            self.status_message = "STOP: motion cleared; release deadman and press again to drive"
            return
        if number in self.cfg.all_pumps_off_buttons:
            self._all_pumps_off()
            return
        if number == self.cfg.apply_servo_button:
            self._apply_servo()
            return
        if number == self.cfg.reset_science_button:
            self._reset_science(now)
            return
        if self._modifier_held() and number in self.cfg.pump_toggle_buttons:
            index = self.cfg.pump_toggle_buttons.index(number)
            self._toggle_pump(int(self.cfg.pump_toggle_ids[index]), now)
            return

    def _on_button_release(self, number: int, now: float) -> None:
        if number == self.cfg.stop_button:
            self._stop_override = False
            self.status_message = "Stop button released; release and press deadman again to drive"

    # ------------------------------------------------------------------ velocity output
    def _shape(self, raw: int, invert: bool) -> float:
        value = self._clamp_axis(raw) / float(AXIS_MAX)
        if invert:
            value = -value
        magnitude = abs(value)
        deadzone = float(self.cfg.stick_deadzone)
        if magnitude <= deadzone:
            return 0.0
        scaled = (magnitude - deadzone) / (1.0 - deadzone)
        expo = float(self.cfg.stick_expo)
        shaped = (1.0 - expo) * scaled + expo * (scaled ** 3)
        return math.copysign(shaped, value)

    def stick_fractions(self) -> Tuple[float, float]:
        """Return shaped (throttle, steer) in [-1, 1] for display/telemetry."""
        throttle = self._shape(self._axes.get(self.cfg.axis_throttle, 0), self.cfg.axis_throttle_invert)
        steer = self._shape(self._axes.get(self.cfg.axis_steer, 0), self.cfg.axis_steer_invert)
        return throttle, steer

    def compute_command(self, now: float) -> Tuple[float, float]:
        if self.inhibited or self._stop_override or self._buttons.get(self.cfg.estop_button, False):
            return 0.0, 0.0
        if not self._deadman_held() or not self._deadman_ready():
            return 0.0, 0.0
        throttle, steer = self.stick_fractions()
        linear = throttle * float(self.cfg.max_linear_speed_mps)
        angular = steer * float(self.cfg.max_angular_speed_radps)
        return float(linear), float(angular)
