import math

import pytest

from vishwa_teleop.core import PUMP_ACTION_OFF, PUMP_ACTION_ON, TeleopAction
from vishwa_teleop.joystick_core import JoystickConfig, JoystickConfigError, JoystickCore

LB, RB = 6, 7
BTN_A, BTN_B, BTN_C, BTN_X, BTN_Y, BTN_SELECT, BTN_START = 0, 1, 2, 3, 4, 10, 11
AXIS_LX, AXIS_LY, AXIS_RX, AXIS_HATX, AXIS_HATY = 0, 1, 2, 6, 7


def make_core(now=0.0, **overrides):
    cfg = JoystickConfig(**overrides)
    core = JoystickCore(cfg, now=now)
    return core


def connect(core, now=0.0):
    """Simulate opening the device: all axes/buttons initial at rest."""
    core.reset_inputs()
    core.reset_pump_grace(now)
    for button in range(15):
        core.button(button, False, True, now)
    for axis in range(8):
        core.axis(axis, 0, True, now)


def press(core, button, now):
    core.button(button, True, False, now)


def release(core, button, now):
    core.button(button, False, False, now)


def tap(core, button, now):
    press(core, button, now)
    release(core, button, now)


def hat(core, axis, direction, now):
    """Send a D-pad direction as one press + return to center."""
    value = 32767 if direction in ("right", "down") else -32767
    core.axis(axis, 0, False, now)  # ensure the hat was centered first
    core.axis(axis, value, False, now)
    core.axis(axis, 0, False, now)


def drive(core, now=0.2, throttle=-32767, steer=32767):
    press(core, LB, now)
    core.axis(AXIS_LY, throttle, False, now)
    core.axis(AXIS_RX, steer, False, now)


def test_default_config_validates_with_connected_gamepad_mapping():
    JoystickConfig().validate()


@pytest.mark.parametrize(
    "overrides,needle",
    [
        ({"estop_button": LB}, "estop"),
        ({"apply_servo_button": BTN_A}, "apply_servo"),
        ({"pump_toggle_buttons": (2,), "pump_toggle_ids": (5, 6)}, "equal length"),
        ({"pump_dpad_pumps": (1, 1, 2, 3)}, "same pump"),
        ({"pump_dpad_pumps": (5, 2, 3, 4)}, "1..4"),
        ({"dpad_axis_x": 1}, "distinct"),
        ({"stick_expo": 1.5}, "stick_expo"),
        ({"stick_deadzone": 0.99}, "stick_deadzone"),
        ({"max_linear_speed_mps": 0.0}, "max_linear_speed_mps"),
        ({"deadman_buttons": ()}, "deadman_buttons"),
    ],
)
def test_config_validation_rejects(overrides, needle):
    with pytest.raises(JoystickConfigError) as excinfo:
        JoystickConfig(**overrides).validate()
    assert needle in str(excinfo.value)


def test_deadman_required_and_release_gives_zero():
    core = make_core()
    connect(core)
    core.axis(AXIS_LY, -32767, False, 0.1)
    core.axis(AXIS_RX, 32767, False, 0.1)
    assert core.compute_command(0.1) == (0.0, 0.0)  # no deadman -> no motion
    press(core, LB, 0.2)
    v, w = core.compute_command(0.2)
    assert v == pytest.approx(0.45)   # stick up -> forward
    assert w == pytest.approx(-0.70)  # stick right -> clockwise / negative yaw
    release(core, LB, 0.3)
    assert core.compute_command(0.3) == (0.0, 0.0)  # deadman release = zero even with sticks deflected
    press(core, LB, 0.4)
    assert core.compute_command(0.4)[0] == pytest.approx(0.45)


def test_held_deadman_at_startup_does_not_arm_until_released():
    core = make_core()
    core.reset_inputs()
    core.button(LB, True, True, 0.0)  # held while joystick was opened
    core.axis(AXIS_LY, -32767, True, 0.0)
    assert core.compute_command(0.1) == (0.0, 0.0)
    release(core, LB, 0.2)
    press(core, LB, 0.3)
    assert core.compute_command(0.3)[0] == pytest.approx(0.45)


def test_stick_shaping_deadzone_and_reverse():
    core = make_core()
    connect(core)
    press(core, LB, 0.0)
    core.axis(AXIS_LY, 1000, False, 0.0)  # 3% -> inside 8% deadzone
    assert core.compute_command(0.0) == (0.0, 0.0)
    core.axis(AXIS_LY, 16384, False, 0.0)
    raw = 16384 / 32767.0
    scaled = (raw - 0.08) / 0.92
    shaped = 0.7 * scaled + 0.3 * scaled ** 3
    assert core.compute_command(0.0)[0] == pytest.approx(-0.45 * shaped, rel=1e-6)  # raw +Y maps to reverse
    core.axis(AXIS_LY, 32767, False, 0.0)  # full down -> reverse
    assert core.compute_command(0.0)[0] == pytest.approx(-0.45)
    core.axis(AXIS_RX, -32767, False, 0.0)  # left -> positive/CCW yaw
    assert core.compute_command(0.0)[1] == pytest.approx(0.70)


def test_a_stop_clears_motion_and_requires_deadman_release_repress():
    core = make_core()
    connect(core)
    drive(core, 0.1)
    assert core.compute_command(0.1)[0] == pytest.approx(0.45)
    press(core, BTN_A, 0.2)
    assert core.compute_command(0.2) == (0.0, 0.0)
    release(core, LB, 0.25)  # deadman released while A held
    press(core, LB, 0.26)    # re-pressing while A still held must not arm
    assert core.compute_command(0.26) == (0.0, 0.0)
    release(core, LB, 0.27)
    release(core, BTN_A, 0.3)
    assert core.compute_command(0.3) == (0.0, 0.0)
    press(core, LB, 0.4)
    assert core.compute_command(0.4)[0] == pytest.approx(0.45)


def test_b_estop_is_unconditional_blocks_science_and_needs_explicit_reset():
    core = make_core(now=0.0)
    connect(core, 0.0)
    drive(core, 0.1)
    press(core, RB, 0.1)
    press(core, BTN_B, 0.2)  # B while RB held must still be E-stop, never a pump combo
    assert core.compute_command(0.2) == (0.0, 0.0)
    assert core.take_estop_request() is not None
    assert core.take_estop_request() is None
    assert core.inhibited
    press(core, BTN_X, 0.25)
    release(core, BTN_X, 0.25)
    assert core.drain_actions() == []  # no science action while locally inhibited
    # Rover reports latched E-stop: local flag is now represented by rover latch.
    core.set_estop(True, True)
    assert core.inhibited
    release(core, BTN_B, 0.3)
    release(core, RB, 0.3)
    # Confirmed reset clears rover latch; deadman is still locked until released and pressed again.
    core.set_estop(False, False)
    assert not core.inhibited
    assert core.compute_command(0.4) == (0.0, 0.0)
    release(core, LB, 0.45)
    press(core, LB, 0.5)
    assert core.compute_command(0.5)[0] == pytest.approx(0.45)


def test_unknown_estop_state_blocks_motion_and_science():
    core = make_core(now=0.0)
    connect(core, 0.0)
    drive(core, 0.1)
    core.set_estop(True, False)  # stale/unknown E-stop state
    assert core.compute_command(0.1) == (0.0, 0.0)
    assert core.inhibited
    press(core, BTN_Y, 0.2)
    raise_cleared = core.drain_actions()
    assert raise_cleared == []


def test_device_loss_local_estop_stays_until_rover_latch_then_reset():
    core = make_core(now=0.0)
    connect(core, 0.0)
    drive(core, 0.1)
    core.request_local_estop("Joystick disconnected; E-stop requested")
    core.reset_inputs()
    assert core.compute_command(0.2) == (0.0, 0.0)
    core.set_estop(False, False)  # stale pre-latch rover state must not clear local inhibition
    assert core.inhibited
    core.set_estop(True, True)
    assert core.inhibited
    assert not core._local_estop  # noqa: SLF001
    core.set_estop(False, False)
    assert not core.inhibited
    connect(core, 0.3)
    assert core.compute_command(0.3) == (0.0, 0.0)


def test_dpad_selects_servo_and_preset_and_x_applies():
    core = make_core()
    connect(core)
    assert (core.selected_servo, core.selected_preset) == (1, 1)
    core.axis(AXIS_HATX, 32767, False, 0.1)
    assert core.selected_servo == 2
    core.axis(AXIS_HATX, 32767, False, 0.11)  # repeated event without centering: no double step
    assert core.selected_servo == 2
    core.axis(AXIS_HATX, 0, False, 0.12)
    core.axis(AXIS_HATX, 32767, False, 0.13)
    assert core.selected_servo == 3
    hat(core, AXIS_HATX, "right", 0.14)
    assert core.selected_servo == 1  # wraps
    hat(core, AXIS_HATX, "left", 0.15)
    assert core.selected_servo == 3
    hat(core, AXIS_HATY, "up", 0.16)
    assert core.selected_preset == 2
    hat(core, AXIS_HATY, "up", 0.17)
    assert core.selected_preset == 3
    hat(core, AXIS_HATY, "up", 0.18)
    assert core.selected_preset == 1  # wraps
    hat(core, AXIS_HATY, "down", 0.19)
    assert core.selected_preset == 3
    hat(core, AXIS_HATX, "left", 0.2)  # select servo 2 while preset stays 3
    assert core.selected_servo == 2 and core.selected_preset == 3
    tap(core, BTN_X, 0.3)
    assert core.drain_actions() == [TeleopAction("servo", servo_id=2, command=3)]
    # Selection never moves the rover and never emits an action by itself.
    assert core.compute_command(0.3) == (0.0, 0.0)


def test_servo_apply_respects_gate_and_estop():
    core = make_core()
    connect(core)
    core.science_gate_reason = "ESP32 link down"
    tap(core, BTN_X, 0.1)
    assert core.drain_actions() == []
    core.science_gate_reason = ""
    core.set_estop(True, True)
    tap(core, BTN_X, 0.2)
    assert core.drain_actions() == []


def test_rb_dpad_toggles_pumps_from_feedback_without_changing_selection():
    core = make_core(now=0.0)
    connect(core, 0.0)
    core.set_pump_feedback(0, True)
    before = (core.selected_servo, core.selected_preset)
    press(core, RB, 2.0)
    hat(core, AXIS_HATX, "left", 2.0)
    hat(core, AXIS_HATX, "right", 2.1)
    hat(core, AXIS_HATY, "up", 2.2)
    hat(core, AXIS_HATY, "down", 2.3)
    actions = core.drain_actions()
    assert actions == [
        TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON),
        TeleopAction("pump", pump_id=2, pump_action=PUMP_ACTION_ON),
        TeleopAction("pump", pump_id=3, pump_action=PUMP_ACTION_ON),
        TeleopAction("pump", pump_id=4, pump_action=PUMP_ACTION_ON),
    ]
    assert (core.selected_servo, core.selected_preset) == before
    # Feedback says pump 2 and 4 are ON -> next toggles resolve to OFF for those, ON for others.
    core.set_pump_feedback(0x0A, True)
    hat(core, AXIS_HATX, "right", 2.4)
    hat(core, AXIS_HATY, "down", 2.5)
    hat(core, AXIS_HATX, "left", 2.6)
    assert core.drain_actions() == [
        TeleopAction("pump", pump_id=2, pump_action=PUMP_ACTION_OFF),
        TeleopAction("pump", pump_id=4, pump_action=PUMP_ACTION_OFF),
        TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON),
    ]


def test_rb_plus_c_toggles_pump5_only_with_modifier():
    core = make_core(now=0.0)
    connect(core, 0.0)
    core.set_pump_feedback(0, True)
    tap(core, BTN_C, 2.0)  # C without RB: unassigned
    assert core.drain_actions() == []
    press(core, RB, 2.1)
    tap(core, BTN_C, 2.1)
    release(core, RB, 2.2)
    assert core.drain_actions() == [TeleopAction("pump", pump_id=5, pump_action=PUMP_ACTION_ON)]


def test_pump_toggles_require_grace_fresh_feedback_gate_and_not_estop():
    core = make_core(now=0.0, pump_startup_grace_s=1.5)
    connect(core, 0.0)
    press(core, RB, 0.5)
    core.set_pump_feedback(0, True)
    hat(core, AXIS_HATX, "left", 0.5)  # during startup grace
    assert core.drain_actions() == []
    assert "startup" in core.status_message.lower()
    core.set_pump_feedback(0, False)
    hat(core, AXIS_HATX, "left", 2.0)  # no fresh feedback
    assert core.drain_actions() == []
    assert "feedback" in core.status_message.lower()
    core.set_pump_feedback(0, True)
    core.science_gate_reason = "rover safety has not enabled science/motion"
    hat(core, AXIS_HATX, "left", 2.1)
    assert core.drain_actions() == []
    core.science_gate_reason = ""
    core.set_estop(True, True)
    hat(core, AXIS_HATX, "left", 2.2)
    assert core.drain_actions() == []
    core.set_estop(False, False)
    hat(core, AXIS_HATX, "left", 2.3)
    assert core.drain_actions() == [TeleopAction("pump", pump_id=1, pump_action=PUMP_ACTION_ON)]


def test_disabled_dpad_pump_slot_does_nothing():
    core = make_core(now=0.0, pump_dpad_pumps=(1, 0, 3, 4))
    connect(core, 0.0)
    core.set_pump_feedback(0, True)
    press(core, RB, 2.0)
    hat(core, AXIS_HATX, "right", 2.0)
    assert core.drain_actions() == []


def test_y_and_select_all_pumps_off_unconditionally_even_with_modifier():
    core = make_core(now=0.0)
    connect(core, 0.0)
    tap(core, BTN_Y, 0.2)
    assert core.drain_actions() == [TeleopAction("all_pumps_off")]
    press(core, RB, 0.3)
    tap(core, BTN_Y, 0.3)  # Y with modifier must still be ALL_OFF, not a pump toggle
    assert core.drain_actions() == [TeleopAction("all_pumps_off")]
    release(core, RB, 0.4)
    tap(core, BTN_SELECT, 0.5)
    assert core.drain_actions() == [TeleopAction("all_pumps_off")]


def test_all_pumps_off_blocked_by_estop_and_gate():
    core = make_core(now=0.0)
    connect(core, 0.0)
    core.science_gate_reason = "ESP32 link down"
    tap(core, BTN_Y, 0.1)
    assert core.drain_actions() == []
    core.science_gate_reason = ""
    core.set_estop(True, True)
    tap(core, BTN_SELECT, 0.2)
    assert core.drain_actions() == []


def test_start_twice_confirms_science_reset_with_window_and_estop_guard():
    core = make_core(now=0.0, reset_confirm_window_s=3.0)
    connect(core, 0.0)
    tap(core, BTN_START, 1.0)
    assert core.drain_actions() == []
    assert "confirm" in core.status_message.lower()
    tap(core, BTN_START, 3.5)
    assert core.drain_actions() == [TeleopAction("reset_science")]
    # Timeout expires confirmation.
    tap(core, BTN_START, 10.0)
    tap(core, BTN_START, 13.1)
    assert core.drain_actions() == []
    # E-stop blocks and clears pending confirmation.
    tap(core, BTN_START, 20.0)
    core.set_estop(True, True)
    tap(core, BTN_START, 20.2)
    assert core.drain_actions() == []


def test_initial_events_never_trigger_actions_or_skip_deadman():
    core = make_core(now=0.0)
    core.reset_inputs()
    # Boot snapshot with B, Start, X, Y pressed, RB held, D-pad deflected and LB pressed.
    for button in (BTN_B, BTN_START, BTN_X, BTN_Y, RB, LB):
        core.button(button, True, True, 0.0)
    core.axis(AXIS_HATX, 32767, True, 0.0)
    core.axis(AXIS_LY, -32767, True, 0.0)
    assert core.take_estop_request() is None
    assert core.drain_actions() == []
    assert core.selected_servo == 1
    assert core.compute_command(0.1) == (0.0, 0.0)  # B held/inhibited and deadman never released
    for button in (BTN_B, BTN_START, BTN_X, BTN_Y, RB, LB):
        core.button(button, False, False, 0.2)
    assert not core.inhibited  # B released without ever generating a request
