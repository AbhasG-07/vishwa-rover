"""Backend-independent keyboard teleoperation state machine.

This module has no ROS, pygame or terminal dependencies so all safety-relevant
keyboard behaviour can be unit tested deterministically.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, FrozenSet, List, Optional, Set, Tuple

# Logical movement actions.
FORWARD = "forward"
REVERSE = "reverse"
TURN_LEFT = "turn_left"
TURN_RIGHT = "turn_right"
ROTATE_CCW = "rotate_ccw"
ROTATE_CW = "rotate_cw"
MOVEMENT_ACTIONS = (FORWARD, REVERSE, TURN_LEFT, TURN_RIGHT, ROTATE_CCW, ROTATE_CW)

# Science action numbers mirror ScienceServoCommand / SciencePumpCommand constants.
SERVO_COMMAND_PRESET_1 = 1
SERVO_COMMAND_PRESET_2 = 2
SERVO_COMMAND_PRESET_3 = 3
PUMP_ACTION_OFF = 0
PUMP_ACTION_ON = 1


@dataclass(frozen=True)
class TeleopConfig:
    normal_linear_speed_mps: float = 0.45
    normal_angular_speed_radps: float = 0.70
    slow_linear_speed_mps: float = 0.18
    slow_angular_speed_radps: float = 0.30
    rotate_angular_speed_radps: float = 0.70
    slow_rotate_angular_speed_radps: float = 0.30
    pump_startup_grace_s: float = 1.5
    terminal_pulse_s: float = 0.45
    terminal_stop_override_s: float = 0.8
    terminal_repeat_guard_s: float = 0.8
    reset_confirm_window_s: float = 3.0
    deadman_timeout_s: float = 0.30
    keymap_forward: Tuple[str, ...] = ("w",)
    keymap_reverse: Tuple[str, ...] = ("s",)
    keymap_turn_left: Tuple[str, ...] = ("a",)
    keymap_turn_right: Tuple[str, ...] = ("d",)
    keymap_rotate_ccw: Tuple[str, ...] = ("q",)
    keymap_rotate_cw: Tuple[str, ...] = ("e",)
    keymap_stop: Tuple[str, ...] = ("space",)
    keymap_exit: Tuple[str, ...] = ("escape",)
    keymap_pump_toggle: Tuple[str, ...] = ("z", "x", "c", "v", "b")
    keymap_all_pumps_off: Tuple[str, ...] = ("f",)
    keymap_servo_presets: Tuple[str, ...] = ("1", "2", "3", "4", "5", "6", "7", "8", "9")
    keymap_reset_science: Tuple[str, ...] = ("r",)

    def validate(self) -> None:
        positive = [
            "normal_linear_speed_mps",
            "normal_angular_speed_radps",
            "slow_linear_speed_mps",
            "slow_angular_speed_radps",
            "rotate_angular_speed_radps",
            "slow_rotate_angular_speed_radps",
            "pump_startup_grace_s",
            "terminal_pulse_s",
            "terminal_stop_override_s",
            "terminal_repeat_guard_s",
            "reset_confirm_window_s",
            "deadman_timeout_s",
        ]
        for name in positive:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be a finite value > 0")
        if self.slow_linear_speed_mps > self.normal_linear_speed_mps:
            raise ValueError("slow_linear_speed_mps must not exceed normal_linear_speed_mps")
        if self.slow_angular_speed_radps > self.normal_angular_speed_radps:
            raise ValueError("slow_angular_speed_radps must not exceed normal_angular_speed_radps")
        if self.slow_rotate_angular_speed_radps > self.rotate_angular_speed_radps:
            raise ValueError("slow_rotate_angular_speed_radps must not exceed rotate_angular_speed_radps")
        if len(self.keymap_pump_toggle) != 5:
            raise ValueError("keymap_pump_toggle must contain exactly five keys (pumps 1..5)")
        if len(self.keymap_servo_presets) != 9:
            raise ValueError("keymap_servo_presets must contain exactly nine keys (3 servos x 3 presets)")
        self._validate_keymap()

    def _validate_keymap(self) -> None:
        groups = {
            "forward": self.keymap_forward,
            "reverse": self.keymap_reverse,
            "turn_left": self.keymap_turn_left,
            "turn_right": self.keymap_turn_right,
            "rotate_ccw": self.keymap_rotate_ccw,
            "rotate_cw": self.keymap_rotate_cw,
            "stop": self.keymap_stop,
            "exit": self.keymap_exit,
            "all_pumps_off": self.keymap_all_pumps_off,
            "reset_science": self.keymap_reset_science,
        }
        seen: Dict[str, str] = {}
        for name, keys in groups.items():
            for key in keys:
                normalized = normalize_key(key)
                if not normalized:
                    raise ValueError(f"empty key in keymap_{name}")
                if normalized in seen:
                    raise ValueError(f"key '{normalized}' is assigned to both keymap_{seen[normalized]} and keymap_{name}")
                seen[normalized] = name
        for index, key in enumerate(self.keymap_pump_toggle):
            normalized = normalize_key(key)
            if normalized in seen:
                raise ValueError(f"pump key '{normalized}' collides with keymap_{seen[normalized]}")
            seen[normalized] = f"pump_{index + 1}"
        for index, key in enumerate(self.keymap_servo_presets):
            normalized = normalize_key(key)
            if normalized in seen:
                raise ValueError(f"servo preset key '{normalized}' collides with keymap_{seen[normalized]}")
            seen[normalized] = f"servo_preset_{index + 1}"
        for name, keys in groups.items():
            if len(set(keys)) != len(keys):
                raise ValueError(f"duplicate key inside keymap_{name}")

    def movement_for_key(self, char: str) -> Optional[str]:
        key = normalize_key(char)
        mapping = {
            **{normalize_key(k): FORWARD for k in self.keymap_forward},
            **{normalize_key(k): REVERSE for k in self.keymap_reverse},
            **{normalize_key(k): TURN_LEFT for k in self.keymap_turn_left},
            **{normalize_key(k): TURN_RIGHT for k in self.keymap_turn_right},
            **{normalize_key(k): ROTATE_CCW for k in self.keymap_rotate_ccw},
            **{normalize_key(k): ROTATE_CW for k in self.keymap_rotate_cw},
        }
        return mapping.get(key)

    def preset_for_key(self, char: str) -> Optional[Tuple[int, int]]:
        """Return (servo_id 1..3, preset command 1..3) for a science key."""
        key = normalize_key(char)
        for index, candidate in enumerate(self.keymap_servo_presets):
            if key == normalize_key(candidate):
                return (index // 3) + 1, SERVO_COMMAND_PRESET_1 + (index % 3)
        return None

    def pump_for_key(self, char: str) -> Optional[int]:
        """Return pump_id 1..5 for a pump toggle key."""
        key = normalize_key(char)
        for index, candidate in enumerate(self.keymap_pump_toggle):
            if key == normalize_key(candidate):
                return index + 1
        return None


def normalize_key(key: str) -> str:
    text = str(key)
    if text == " ":
        return "space"
    if len(text) == 1 and text.isalpha():
        return text.lower()
    return text.lower()


@dataclass(frozen=True)
class TeleopAction:
    kind: str  # "servo" | "pump" | "reset_science"
    servo_id: int = 0
    command: int = 0
    pump_id: int = 0
    pump_action: int = 0


class TeleopCore:
    """Keyboard state machine.

    Pygame/evdev-style backends use press()/release()/set_modifiers() where key
    release events exist. Terminal fallback backends use tap() where movement
    keys become short deadman pulses refreshed by auto-repeat.
    """

    def __init__(self, config: TeleopConfig, now: float) -> None:
        config.validate()
        self.cfg = config
        self.pump_unlock_time = now + config.pump_startup_grace_s
        self._held_keys: Set[str] = set()
        self._pulses: Dict[str, float] = {}
        self._pulse_slow: Dict[str, bool] = {}
        self._stop_override = False
        self._terminal_stop_until = 0.0
        self._shift = False
        self._ctrl = False
        self._terminal_last_event: Dict[str, float] = {}
        self.exit_requested = False
        self.exit_reason = ""
        self._actions: List[TeleopAction] = []
        self.status_message = "Ready"
        self._reset_confirm_deadline: Optional[float] = None
        # Context mirrored from ROS feedback. They only gate, never fake state.
        self.estop_latched = False
        self.estop_active = False
        self.pump_feedback_ok = False
        self.pump_on_mask = 0
        self.science_gate_reason = ""

    # ------------------------------------------------------------------ context
    def set_estop(self, active: bool, latched: bool) -> None:
        was_active = self.estop_active
        self.estop_latched = bool(latched)
        self.estop_active = bool(active or latched)
        if self.estop_active and not was_active:
            # Clear motion only on entering the stop state so a persistent
            # stop does not repeatedly erase unrelated UI/action state.
            self._held_keys.clear()
            self._pulses.clear()

    def set_pump_feedback(self, on_mask: int, fresh: bool) -> None:
        self.pump_on_mask = int(on_mask) & 0x1F
        self.pump_feedback_ok = bool(fresh)

    def set_focus_lost(self) -> None:
        self._held_keys.clear()
        self._pulses.clear()
        self._stop_override = False
        self.status_message = "Keyboard focus lost: motion stopped"

    def drain_actions(self) -> List[TeleopAction]:
        actions = list(self._actions)
        self._actions.clear()
        return actions

    def set_modifiers(self, shift: bool, ctrl: bool) -> None:
        self._shift = bool(shift)
        self._ctrl = bool(ctrl)

    def modifiers_slow(self) -> bool:
        # Ctrl explicitly selects normal speed and takes precedence over Shift.
        if self._ctrl:
            return False
        return self._shift

    def _is_stop(self, key: str) -> bool:
        return key in {normalize_key(k) for k in self.cfg.keymap_stop}

    def _is_exit(self, key: str) -> bool:
        return key in {normalize_key(k) for k in self.cfg.keymap_exit}

    # ------------------------------------------------------------------ press/release (true key-up backend)
    def press(self, char: str, now: float) -> None:
        key = normalize_key(char)
        if self._is_exit(key):
            self.exit_requested = True
            self.exit_reason = "operator pressed ESC"
            self._held_keys.clear()
            self._pulses.clear()
            self.status_message = "Stopping rover and exiting teleoperation"
            return
        if self._is_stop(key):
            self._held_keys.clear()
            self._pulses.clear()
            self._stop_override = True
            self.status_message = "STOP: movement keys cleared"
            return
        if self._stop_override:
            return
        if self.cfg.movement_for_key(key) is not None:
            self._held_keys.add(key)
            return
        self._trigger_non_movement(key, now)

    def release(self, char: str) -> None:
        key = normalize_key(char)
        self._held_keys.discard(key)
        if self._is_stop(key):
            self._stop_override = False

    # ------------------------------------------------------------------ terminal tap backend
    def tap(self, char: str, now: float) -> None:
        """Terminal fallback: no key-up events, so movement is a deadman pulse.

        Uppercase letters select slow mode (equivalent to holding SHIFT).
        Non-movement keys are debounced to suppress terminal auto-repeat.
        """
        if not char:
            return
        raw = str(char)
        key = normalize_key(raw)
        if self._is_exit(key):
            self.exit_requested = True
            self.exit_reason = "operator pressed ESC"
            self._held_keys.clear()
            self._pulses.clear()
            self.status_message = "Stopping rover and exiting teleoperation"
            return
        if self._is_stop(key):
            self._pulses.clear()
            self._terminal_stop_until = now + self.cfg.terminal_stop_override_s
            self.status_message = "STOP: all movement pulses cleared"
            self._terminal_last_event[key] = now
            return
        if self.cfg.movement_for_key(key) is not None:
            if now < self._terminal_stop_until:
                return
            self._pulses[key] = now + self.cfg.terminal_pulse_s
            self._pulse_slow[key] = len(raw) == 1 and raw.isalpha() and raw.isupper()
            return
        # Non-movement keys: suppress auto-repeat by requiring a quiet gap.
        last = self._terminal_last_event.get(key)
        self._terminal_last_event[key] = now
        if last is not None and (now - last) < self.cfg.terminal_repeat_guard_s:
            return
        self._trigger_non_movement(key, now)

    # ------------------------------------------------------------------ shared trigger logic
    def _trigger_non_movement(self, key: str, now: float) -> None:
        preset = self.cfg.preset_for_key(key)
        if preset is not None:
            if self.estop_active or self.estop_latched:
                self.status_message = "Servo preset ignored: emergency stop is active/latched"
                return
            if self.science_gate_reason:
                self.status_message = f"Servo preset ignored: {self.science_gate_reason}"
                return
            servo_id, command = preset
            self._actions.append(TeleopAction(kind="servo", servo_id=servo_id, command=command))
            self.status_message = f"Servo {servo_id} preset {command} requested"
            return

        if key in {normalize_key(k) for k in self.cfg.keymap_all_pumps_off}:
            if self.estop_active or self.estop_latched:
                self.status_message = "All-pumps-OFF ignored by teleop: emergency stop is already active/latched"
                return
            if self.science_gate_reason:
                self.status_message = f"All-pumps-OFF ignored: {self.science_gate_reason}"
                return
            self._actions.append(TeleopAction(kind="all_pumps_off"))
            self.status_message = "All pumps OFF requested"
            return

        pump_id = self.cfg.pump_for_key(key)
        if pump_id is not None:
            if now < self.pump_unlock_time:
                self.status_message = "Pump toggles locked during startup grace period"
                return
            if self.estop_active or self.estop_latched:
                self.status_message = "Pump toggle ignored: emergency stop is active/latched"
                return
            if not self.pump_feedback_ok:
                self.status_message = "Pump toggle ignored: fresh ESP32 pump feedback required"
                return
            if self.science_gate_reason:
                self.status_message = f"Pump toggle ignored: {self.science_gate_reason}"
                return
            currently_on = bool(self.pump_on_mask & (1 << (pump_id - 1)))
            # Resolve toggle from the latest ESP32-reported output state, never
            # from an assumed local toggle variable.
            action = PUMP_ACTION_OFF if currently_on else PUMP_ACTION_ON
            self._actions.append(TeleopAction(kind="pump", pump_id=pump_id, pump_action=action))
            self.status_message = f"Pump {pump_id} {'OFF' if currently_on else 'ON'} requested (from feedback)"
            return

        if key in {normalize_key(k) for k in self.cfg.keymap_reset_science}:
            if self.estop_active or self.estop_latched:
                self.status_message = "Science reset refused: emergency stop is active/latched"
                self._reset_confirm_deadline = None
                return
            if self._reset_confirm_deadline is not None and now <= self._reset_confirm_deadline:
                self._actions.append(TeleopAction(kind="reset_science"))
                self._reset_confirm_deadline = None
                self.status_message = "Science safe-state reset requested"
            else:
                self._reset_confirm_deadline = now + self.cfg.reset_confirm_window_s
                self.status_message = "Press R again to confirm science safe-state reset"

    # ------------------------------------------------------------------ command generation
    def expire(self, now: float) -> None:
        for key in [k for k, expiry in self._pulses.items() if expiry <= now]:
            self._pulses.pop(key, None)
            self._pulse_slow.pop(key, None)

    def active_movement_keys(self, now: float) -> List[Tuple[str, str, bool]]:
        """Return list of (key, action, slow) currently active."""
        self.expire(now)
        active: List[Tuple[str, str, bool]] = []
        for key in sorted(self._held_keys):
            action = self.cfg.movement_for_key(key)
            if action is not None:
                active.append((key, action, self.modifiers_slow()))
        for key, expiry in sorted(self._pulses.items()):
            if expiry > now:
                action = self.cfg.movement_for_key(key)
                if action is not None:
                    active.append((key, action, self._pulse_slow.get(key, False)))
        return active

    def compute_command(self, now: float) -> Tuple[float, float]:
        """Return (linear_mps, angular_radps). Zero whenever no movement key is held."""
        if self._stop_override or now < self._terminal_stop_until:
            return 0.0, 0.0
        cfg = self.cfg
        linear = 0.0
        angular = 0.0
        for _key, action, slow in self.active_movement_keys(now):
            if action == FORWARD:
                linear += cfg.slow_linear_speed_mps if slow else cfg.normal_linear_speed_mps
            elif action == REVERSE:
                linear -= cfg.slow_linear_speed_mps if slow else cfg.normal_linear_speed_mps
            elif action == TURN_LEFT:
                angular += cfg.slow_angular_speed_radps if slow else cfg.normal_angular_speed_radps
            elif action == TURN_RIGHT:
                angular -= cfg.slow_angular_speed_radps if slow else cfg.normal_angular_speed_radps
            elif action == ROTATE_CCW:
                angular += cfg.slow_rotate_angular_speed_radps if slow else cfg.rotate_angular_speed_radps
            elif action == ROTATE_CW:
                angular -= cfg.slow_rotate_angular_speed_radps if slow else cfg.rotate_angular_speed_radps
        linear_limit = cfg.normal_linear_speed_mps
        angular_limit = max(cfg.normal_angular_speed_radps, cfg.rotate_angular_speed_radps)
        linear = max(-linear_limit, min(linear_limit, linear))
        angular = max(-angular_limit, min(angular_limit, angular))
        # Kill tiny roundoff values; exact zero when no keys are active.
        if not self.active_movement_keys(now):
            return 0.0, 0.0
        return float(linear), float(angular)
