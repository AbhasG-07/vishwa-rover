"""Pure-Python safety state machine tests."""

import pytest

from vishwa_safety.safety_core import SafetyConfig, SafetyCore

CFG = SafetyConfig()


def healthy(core, t, teensy_state=1):
    core.note_base_heartbeat(t)
    core.note_cmd_vel(t)
    core.note_motor_controller(t)
    core.note_teensy_status(t, teensy_state, 0)
    core.note_teensy_feedback(t)
    core.note_esp32_status(t, False, False)


def test_initial_state_is_not_motion_allowed_but_not_latched():
    core = SafetyCore(CFG)
    snap = core.update(0.0)
    assert not snap["motion_allowed"]
    assert not snap["estop_latched"]
    assert not core.latched
    assert not snap["hardware_ok"] and not snap["base_link_ok"]


def test_healthy_system_allows_motion():
    core = SafetyCore(CFG)
    healthy(core, 10.0)
    snap = core.update(10.0)
    assert snap["motion_allowed"] and snap["hardware_ok"] and snap["base_link_ok"]
    assert snap["teensy_link_ok"] and snap["esp32_link_ok"] and snap["motor_controller_ok"]
    assert snap["cmd_vel_fresh"]


def test_missing_esp32_blocks_motion_when_required():
    core = SafetyCore(CFG)
    healthy(core, 1.0)
    core2 = SafetyCore(SafetyConfig(require_esp32=True))
    core2.note_base_heartbeat(1.0)
    core2.note_motor_controller(1.0)
    core2.note_teensy_status(1.0, 1, 0)
    core2.note_teensy_feedback(1.0)
    snap = core2.update(1.0)
    assert snap["esp32_link_ok"] is False and snap["motion_allowed"] is False
    core3 = SafetyCore(SafetyConfig(require_esp32=False))
    core3.note_base_heartbeat(1.0)
    core3.note_motor_controller(1.0)
    core3.note_teensy_status(1.0, 1, 0)
    core3.note_teensy_feedback(1.0)
    snap = core3.update(1.0)
    assert snap["esp32_link_ok"] is True and snap["motion_allowed"] is True


@pytest.mark.parametrize(
    "drop,expected_source",
    [
        ("heartbeat", "base_link_loss"),
        ("cmd", "base_link_loss"),  # stale heartbeat is enough; cmd alone does not latch
        ("teensy_status", "teensy_link_loss"),
        ("teensy_feedback", "teensy_link_loss"),
        ("esp32", "esp32_link_loss"),
        ("motor", "motor_controller_loss"),
    ],
)
def test_link_loss_after_healthy_latches(drop, expected_source):
    core = SafetyCore(CFG)
    healthy(core, 1.0)
    assert core.update(1.0)["motion_allowed"]
    t = 3.0
    if drop == "heartbeat":
        core.note_cmd_vel(t)
        core.note_motor_controller(t)
        core.note_teensy_status(t, 1, 0)
        core.note_teensy_feedback(t)
        core.note_esp32_status(t, False, False)
    elif drop == "teensy_status":
        # feedback alone keeps the link alive by design; drop both streams
        core.note_base_heartbeat(t)
        core.note_motor_controller(t)
        core.note_esp32_status(t, False, False)
    elif drop == "teensy_feedback":
        # status alone cannot keep the link alive
        core.note_base_heartbeat(t)
        core.note_motor_controller(t)
        core.note_teensy_status(t, 1, 0)
        core.note_esp32_status(t, False, False)
    elif drop == "esp32":
        core.note_base_heartbeat(t)
        core.note_motor_controller(t)
        core.note_teensy_status(t, 1, 0)
        core.note_teensy_feedback(t)
    elif drop == "motor":
        core.note_base_heartbeat(t)
        core.note_teensy_status(t, 1, 0)
        core.note_teensy_feedback(t)
        core.note_esp32_status(t, False, False)
    else:  # cmd only: everything else fresh; cmd_vel_fresh goes false but no latch
        core.note_base_heartbeat(t)
        core.note_motor_controller(t)
        core.note_teensy_status(t, 1, 0)
        core.note_teensy_feedback(t)
        core.note_esp32_status(t, False, False)
    snap = core.update(t)
    if drop == "cmd":
        # cmd_vel freshness is informational here: motor_controller stops on
        # its own cmd_vel timeout, while teleop heartbeat loss is the latch.
        assert not snap["estop_latched"] and not snap["cmd_vel_fresh"]
        assert snap["motion_allowed"]
    else:
        assert not snap["motion_allowed"]
        assert snap["estop_latched"]
        assert snap["estop_source"] == expected_source


def test_initial_absence_does_not_latch_even_after_time():
    core = SafetyCore(CFG)
    snap = core.update(100.0)
    assert not core.latched and not snap["motion_allowed"]


def test_estop_request_latches_and_ignores_second_source():
    core = SafetyCore(CFG)
    healthy(core, 1.0)
    core.request_estop("base_teleop", "operator pressed ESC", 1.0)
    snap = core.update(1.0)
    assert snap["estop_latched"] and snap["estop_source"] == "base_teleop"
    assert not snap["motion_allowed"]
    core.request_estop("other", "another request", 1.0)
    snap = core.update(1.0)
    assert snap["estop_source"] == "base_teleop" and snap["estop_reason"] == "operator pressed ESC"
    assert core.latch_count == 1


@pytest.mark.parametrize("state", [2, 3, 4])
def test_teensy_fault_state_latches(state):
    core = SafetyCore(CFG)
    healthy(core, 1.0, teensy_state=state)
    snap = core.update(1.0)
    assert snap["estop_latched"] and snap["estop_source"] == "teensy"
    assert not snap["motion_allowed"]


def test_esp32_watchdog_latches():
    core = SafetyCore(CFG)
    core.note_base_heartbeat(1.0)
    core.note_motor_controller(1.0)
    core.note_teensy_status(1.0, 1, 0)
    core.note_teensy_feedback(1.0)
    core.note_esp32_status(1.0, False, True)
    snap = core.update(1.0)
    assert snap["estop_latched"] and snap["estop_source"] == "esp32"
    assert "WATCHDOG_LATCHED" in snap["estop_reason"]


def test_reset_requires_confirmation_links_and_latch():
    core = SafetyCore(CFG)
    assert core.reset(1.0)[0] is False  # nothing latched
    healthy(core, 1.0)
    core.request_estop("base", "test", 1.0)
    core.update(1.0)
    # All links are still fresh at t=1.1; reset succeeds.
    ok, message = core.reset(1.1)
    assert ok and "Latch cleared" in message
    assert not core.latched and core.source == ""
    snap = core.update(1.1)
    assert not snap["estop_latched"] and snap["motion_allowed"]


def test_reset_refused_when_link_missing():
    core = SafetyCore(CFG)
    healthy(core, 1.0)
    core.request_estop("base", "test", 1.0)
    core.update(1.0)
    ok, message = core.reset(5.0)  # every link is now stale
    assert not ok and "Reset refused" in message and core.latched
    # Refresh only base heartbeat; still refused because hardware links are stale.
    core.note_base_heartbeat(10.0)
    ok, message = core.reset(10.0)
    assert not ok and "Teensy" in message


def test_reset_grace_ignores_stale_fault_then_relatches_if_persistent():
    core = SafetyCore(CFG)
    healthy(core, 1.0, teensy_state=3)
    assert core.update(1.0)["estop_latched"]
    # Pretend the operator was quick and links are still fresh at 1.1.
    healthy(core, 1.1, teensy_state=3)  # firmware still reports old latched state
    ok, _ = core.reset(1.1)
    assert ok
    # A stale pre-reset fault frame within grace must not immediately re-latch.
    healthy(core, 1.2, teensy_state=3)
    snap = core.update(1.2)
    assert not snap["estop_latched"]
    # After grace, a persistent firmware fault re-latches the system.
    healthy(core, 1.1 + CFG.firmware_reset_grace_s + 0.1, teensy_state=3)
    snap = core.update(1.1 + CFG.firmware_reset_grace_s + 0.1)
    assert snap["estop_latched"] and snap["estop_source"] == "teensy"


def test_reset_grace_clears_when_bridge_resets_firmware():
    core = SafetyCore(CFG)
    healthy(core, 1.0, teensy_state=2)
    assert core.update(1.0)["estop_latched"]
    ok, _ = core.reset(1.05)
    assert ok
    # Within grace the bridge resets firmware; status becomes BOOT_SAFE and stays healthy.
    t = 1.2
    healthy(core, t, teensy_state=0)
    assert not core.update(t)["estop_latched"]
    t = 1.05 + CFG.firmware_reset_grace_s + 0.1
    healthy(core, t, teensy_state=1)
    snap = core.update(t)
    assert not snap["estop_latched"] and snap["motion_allowed"]


def test_config_validation():
    with pytest.raises(ValueError):
        SafetyConfig(base_heartbeat_timeout_s=0.0).validate()
    with pytest.raises(ValueError):
        SafetyConfig(firmware_reset_grace_s=-1.0).validate()
