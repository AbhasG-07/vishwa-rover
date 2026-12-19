import pytest

from vishwa_teleop.core import (
    FORWARD,
    PUMP_ACTION_OFF,
    PUMP_ACTION_ON,
    SERVO_COMMAND_PRESET_1,
    SERVO_COMMAND_PRESET_2,
    SERVO_COMMAND_PRESET_3,
    TeleopAction,
    TeleopConfig,
    TeleopCore,
)


def make_core(now=100.0, **overrides):
    cfg = TeleopConfig(**overrides)
    return TeleopCore(cfg, now=now)


def test_config_validation_detects_collisions_and_bad_speeds():
    with pytest.raises(ValueError):
        TeleopConfig(keymap_forward=("w",), keymap_turn_left=("w",)).validate()
    with pytest.raises(ValueError):
        TeleopConfig(keymap_pump_toggle=("z", "x")).validate()
    with pytest.raises(ValueError):
        TeleopConfig(slow_linear_speed_mps=9.0).validate()
    with pytest.raises(ValueError):
        TeleopConfig(pump_startup_grace_s=0.0).validate()
    # Custom non-colliding mapping is valid.
    TeleopConfig(
        keymap_forward=("i",),
        keymap_reverse=("k",),
        keymap_turn_left=("j",),
        keymap_turn_right=("l",),
        keymap_rotate_ccw=("u",),
        keymap_rotate_cw=("o",),
        keymap_pump_toggle=("1", "2", "3", "4", "5"),
        keymap_servo_presets=("f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9"),
        keymap_reset_science=("r",),
    ).validate()


def test_forward_reverse_stop_and_deadman_release():
    core = make_core()
    core.press("w", 100.0)
    assert core.compute_command(100.0) == pytest.approx((0.45, 0.0))
    core.release("w")
    assert core.compute_command(100.0) == (0.0, 0.0)
    core.press("s", 100.1)
    assert core.compute_command(100.1) == pytest.approx((-0.45, 0.0))
    core.release("s")
    assert core.compute_command(100.1) == (0.0, 0.0)
    core.press("W", 100.2)  # pygame backend uses modifiers, key case is normalized
    assert core.compute_command(100.2) == pytest.approx((0.45, 0.0))


def test_shift_slow_and_ctrl_normal_override():
    core = make_core()
    core.press("w", 100.0)
    core.set_modifiers(shift=True, ctrl=False)
    assert core.compute_command(100.0) == pytest.approx((0.18, 0.0))
    core.set_modifiers(shift=False, ctrl=True)
    assert core.compute_command(100.0) == pytest.approx((0.45, 0.0))
    core.set_modifiers(shift=True, ctrl=True)  # CTRL explicitly selects normal
    assert core.compute_command(100.0) == pytest.approx((0.45, 0.0))
    core.set_modifiers(shift=False, ctrl=False)
    core.release("w")


def test_turn_rotate_and_simultaneous_arc():
    core = make_core()
    core.press("a", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.0, 0.70))
    core.release("a")
    core.press("d", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.0, -0.70))
    core.release("d")
    core.press("q", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.0, 0.70))
    core.release("q")
    core.press("e", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.0, -0.70))
    core.release("e")
    # W + D => forward + clockwise/right turn.
    core.press("w", 1.0)
    core.press("d", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.45, -0.70))
    core.release("d")
    assert core.compute_command(1.0) == pytest.approx((0.45, 0.0))
    core.release("w")
    assert core.compute_command(1.0) == (0.0, 0.0)


def test_opposite_keys_cancel():
    core = make_core()
    core.press("w", 1.0)
    core.press("s", 1.0)
    assert core.compute_command(1.0) == (0.0, 0.0)
    core.release("w")
    assert core.compute_command(1.0) == pytest.approx((-0.45, 0.0))


def test_space_stops_immediately_and_requires_repress():
    core = make_core()
    core.press("w", 1.0)
    core.press("d", 1.0)
    core.press("space", 1.0)
    assert core.compute_command(1.0) == (0.0, 0.0)
    # Movement keydown is ignored while stop is held, even if pressed again.
    core.press("w", 1.1)
    assert core.compute_command(1.1) == (0.0, 0.0)
    core.release("space")
    assert core.compute_command(1.2) == (0.0, 0.0)  # no stale W resumes
    core.press("w", 1.2)
    assert core.compute_command(1.2) == pytest.approx((0.45, 0.0))


def test_focus_loss_clears_motion():
    core = make_core()
    core.press("w", 1.0)
    core.press("q", 1.0)
    core.press("1", 1.0)
    assert core.drain_actions() == [TeleopAction("servo", servo_id=1, command=SERVO_COMMAND_PRESET_1)]
    core.set_focus_lost()
    assert core.compute_command(1.0) == (0.0, 0.0)
    core.press("1", 1.1)
    assert core.drain_actions() == [TeleopAction("servo", servo_id=1, command=SERVO_COMMAND_PRESET_1)]


def test_terminal_pulses_deadman_and_uppercase_slow():
    core = make_core(terminal_pulse_s=0.4)
    core.tap("w", 10.0)
    assert core.compute_command(10.1) == pytest.approx((0.45, 0.0))
    core.tap("w", 10.2)  # auto-repeat refreshes pulse
    assert core.compute_command(10.5) == pytest.approx((0.45, 0.0))
    assert core.compute_command(10.61) == (0.0, 0.0)  # released -> deadman expiry
    core.tap("W", 11.0)
    assert core.compute_command(11.1) == pytest.approx((0.18, 0.0))
    # Tapping A while W pulse is alive combines into an arc.
    core.tap("d", 11.1)
    assert core.compute_command(11.1) == pytest.approx((0.18, -0.70))
    assert core.compute_command(11.5) == (0.0, 0.0)


def test_terminal_space_stop_override_blocks_immediate_repeat():
    core = make_core(terminal_pulse_s=0.5, terminal_stop_override_s=0.8)
    core.tap("w", 10.0)
    core.tap(" ", 10.0)
    assert core.compute_command(10.0) == (0.0, 0.0)
    core.tap("w", 10.2)  # OS auto-repeat after SPACE must not restart motion
    assert core.compute_command(10.2) == (0.0, 0.0)
    core.tap("w", 10.9)  # override expired
    assert core.compute_command(10.9) == pytest.approx((0.45, 0.0))


def test_terminal_named_keys_space_and_escape():
    core = make_core(terminal_pulse_s=0.5)
    core.tap("w", 10.0)
    assert core.compute_command(10.0) == pytest.approx((0.45, 0.0))
    core.tap("space", 10.1)  # real TerminalBackend emits the named key "space"
    assert core.compute_command(10.1) == (0.0, 0.0)
    core.tap("s", 10.2)  # stop override also blocks movement
    assert core.compute_command(10.2) == (0.0, 0.0)
    core.tap("escape", 10.2)
    assert core.exit_requested and core.exit_reason.startswith("operator pressed ESC")


def test_terminal_nonmovement_auto_repeat_is_suppressed():
    core = make_core(now=0.0, terminal_repeat_guard_s=0.8, pump_startup_grace_s=0.1)
    core.set_pump_feedback(0, True)
    core.tap("z", 10.2)  # first press after grace -> ON
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON)]
    core.tap("z", 10.5)  # terminal auto-repeat: ignored, and refreshes the quiet-gap timer
    core.tap("z", 10.53)
    core.tap("z", 10.56)
    assert core.drain_actions() == []
    core.tap("z", 11.4)  # deliberate second press after quiet gap; feedback still says OFF -> ON
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON)]
    core.set_pump_feedback(0x01, True)
    core.tap("z", 12.3)
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_OFF)]


def test_pump_toggle_tracks_feedback_not_assumption():
    core = make_core(now=0.0, pump_startup_grace_s=1.5)
    core.set_pump_feedback(0, True)
    # Startup grace prevents accidental pump activation.
    core.press("z", 1.0)
    assert core.drain_actions() == []
    assert "startup" in core.status_message.lower()
    # No feedback -> no toggle.
    core.set_pump_feedback(0, False)
    core.press("z", 2.0)
    core.release("z")
    assert core.drain_actions() == []
    # Toggle ON from feedback mask 0; pressing twice before feedback still sends ON.
    core.set_pump_feedback(0, True)
    core.press("z", 2.1); core.release("z")
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON)]
    assert core.pump_on_mask == 0  # not locally assumed
    core.press("z", 2.2); core.release("z")
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON)]
    # ESP32 reports pump 1 ON; next toggle now resolves to OFF.
    core.set_pump_feedback(0x01, True)
    core.press("z", 2.3); core.release("z")
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_OFF)]
    # Pump 5 maps to bit 4.
    core.set_pump_feedback(0x10, True)
    core.press("b", 2.4); core.release("b")
    assert core.drain_actions() == [TeleopAction("pump", pump_id=5, pump_action=PUMP_ACTION_OFF)]
    # E-stop blocks toggles.
    core.set_estop(True, True)
    core.press("x", 2.5); core.release("x")
    assert core.drain_actions() == []


def test_all_pumps_off_does_not_need_pump_feedback_or_touch_movement():
    core = make_core(now=0.0, pump_startup_grace_s=5.0)
    core.set_pump_feedback(0, False)
    core.press("w", 1.0)
    core.press("f", 1.0)
    core.release("f")
    assert core.drain_actions() == [TeleopAction("all_pumps_off")]
    assert core.compute_command(1.0) == pytest.approx((0.45, 0.0))
    # Works even during startup pump grace (it is a de-energising action).
    core.tap("F", 1.1)
    assert core.drain_actions() == [TeleopAction("all_pumps_off")]
    core.set_estop(True, True)
    core.release("w")
    core.press("f", 1.2); core.release("f")
    assert core.drain_actions() == []


def test_pump_controls_do_not_interfere_with_movement():
    core = make_core(now=0.0, pump_startup_grace_s=0.1)
    core.set_pump_feedback(0, True)
    core.press("w", 1.0)
    core.press("z", 1.0)
    core.release("z")
    assert core.compute_command(1.0) == pytest.approx((0.45, 0.0))
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON)]
    core.press("d", 1.0)
    core.release("w")
    core.release("d")
    assert core.compute_command(1.0) == (0.0, 0.0)


def test_servo_preset_keys_map_to_three_servos_and_three_presets():
    core = make_core()
    expected = {
        "1": (1, SERVO_COMMAND_PRESET_1),
        "2": (1, SERVO_COMMAND_PRESET_2),
        "3": (1, SERVO_COMMAND_PRESET_3),
        "4": (2, SERVO_COMMAND_PRESET_1),
        "5": (2, SERVO_COMMAND_PRESET_2),
        "6": (2, SERVO_COMMAND_PRESET_3),
        "7": (3, SERVO_COMMAND_PRESET_1),
        "8": (3, SERVO_COMMAND_PRESET_2),
        "9": (3, SERVO_COMMAND_PRESET_3),
    }
    for key, (servo, command) in expected.items():
        core.press(key, 1.0)
        core.release(key)
        assert core.drain_actions() == [TeleopAction("servo", servo_id=servo, command=command)]
    core.set_estop(True, True)
    core.press("1", 1.0)
    assert core.drain_actions() == []
    core.set_estop(False, False)
    core.science_gate_reason = "ESP32 link down"
    core.press("1", 1.0)
    assert core.drain_actions() == []


def test_reset_requires_second_press_within_window_and_no_estop():
    core = make_core(reset_confirm_window_s=3.0)
    core.press("r", 1.0); core.release("r")
    assert core.drain_actions() == []
    assert "confirm" in core.status_message.lower()
    core.press("r", 2.0); core.release("r")
    assert core.drain_actions() == [TeleopAction("reset_science")]
    # Timeout expires confirmation.
    core.press("r", 10.0); core.release("r")
    core.press("r", 13.1); core.release("r")
    assert core.drain_actions() == []
    assert "confirm" in core.status_message.lower()
    # E-stop blocks reset.
    core.set_estop(True, True)
    core.press("r", 20.0); core.release("r")
    core.press("r", 20.5); core.release("r")
    assert core.drain_actions() == []


def test_escape_stops_and_exits():
    core = make_core()
    core.press("w", 1.0)
    core.press("escape", 1.0)
    assert core.exit_requested and core.compute_command(1.0) == (0.0, 0.0)


def test_custom_keymap_used():
    core = make_core(
        keymap_forward=("i",),
        keymap_reverse=("k",),
        keymap_turn_left=("j",),
        keymap_turn_right=("l",),
        keymap_reset_science=("m",),
    )
    core.press("w", 1.0)
    assert core.compute_command(1.0) == (0.0, 0.0)  # old key unmapped
    core.release("w")
    core.press("i", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.45, 0.0))
    core.press("j", 1.0)
    assert core.compute_command(1.0) == pytest.approx((0.45, 0.70))
