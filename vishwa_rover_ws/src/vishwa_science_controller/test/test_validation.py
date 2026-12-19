import pytest

from vishwa_science_controller.validation import (
    PUMP_ACTION_ALL_OFF,
    PUMP_ACTION_OFF,
    PUMP_ACTION_ON,
    SERVO_DETACH,
    SERVO_DIRECT_ANGLE,
    SERVO_HOLD,
    SERVO_PRESET_1,
    SERVO_PRESET_3,
    SERVO_SAFE,
    ScienceConfig,
    ScienceConfigError,
    pump_bit,
    servo_targets,
    validate_pump_command,
    validate_servo_command,
)

CFG = ScienceConfig(servo_min_deg=(10.0, 20.0, 30.0), servo_max_deg=(170.0, 160.0, 150.0))


def test_config_validation():
    CFG.validate()
    with pytest.raises(ScienceConfigError):
        ScienceConfig((10.0, 10.0), (170.0, 170.0)).validate()
    with pytest.raises(ScienceConfigError):
        ScienceConfig((10.0, 180.0, 10.0), (170.0, 170.0, 170.0)).validate()
    with pytest.raises(ScienceConfigError):
        ScienceConfig((10.0, 10.0, 10.0), (170.0, 170.0, 10.0)).validate()
    with pytest.raises(ScienceConfigError):
        ScienceConfig((float("nan"), 10.0, 10.0), (170.0, 170.0, 170.0)).validate()


def test_servo_direct_limits_per_channel():
    assert validate_servo_command(1, SERVO_DIRECT_ANGLE, 10.0, CFG) is None
    assert validate_servo_command(1, SERVO_DIRECT_ANGLE, 170.0, CFG) is None
    assert "servo 2" in validate_servo_command(2, SERVO_DIRECT_ANGLE, 15.0, CFG)
    assert "servo 3" in validate_servo_command(3, SERVO_DIRECT_ANGLE, 155.0, CFG)
    # Broadcast direct angle must satisfy every servo's limits.
    assert validate_servo_command(0, SERVO_DIRECT_ANGLE, 90.0, CFG) is None
    assert validate_servo_command(0, SERVO_DIRECT_ANGLE, 25.0, CFG) is not None
    assert validate_servo_command(1, SERVO_DIRECT_ANGLE, float("nan"), CFG) is not None
    assert validate_servo_command(1, SERVO_DIRECT_ANGLE, 10.04, CFG) is None


def test_servo_presets_hold_detach_safe_need_no_angle():
    for cmd in (SERVO_PRESET_1, SERVO_PRESET_3, SERVO_HOLD, SERVO_DETACH, SERVO_SAFE):
        assert validate_servo_command(0, cmd, 999.0, CFG) is None
        assert validate_servo_command(3, cmd, -500.0, CFG) is None
    assert validate_servo_command(4, SERVO_SAFE, 0.0, CFG) is not None
    assert validate_servo_command(1, 7, 0.0, CFG) is not None


def test_targets():
    assert servo_targets(0) == [0, 1, 2]
    assert servo_targets(1) == [0]
    assert servo_targets(3) == [2]
    assert servo_targets(4) == []


def test_pump_validation():
    assert validate_pump_command(0, PUMP_ACTION_ALL_OFF) is None
    assert validate_pump_command(5, PUMP_ACTION_ALL_OFF) is None
    assert validate_pump_command(1, PUMP_ACTION_ON) is None
    assert validate_pump_command(5, PUMP_ACTION_OFF) is None
    assert validate_pump_command(0, PUMP_ACTION_ON) is not None
    assert validate_pump_command(0, PUMP_ACTION_OFF) is not None
    assert validate_pump_command(6, PUMP_ACTION_ON) is not None
    assert validate_pump_command(-1, PUMP_ACTION_OFF) is not None
    assert validate_pump_command(1, 3) is not None
    assert [pump_bit(i) for i in range(1, 6)] == [1, 2, 4, 8, 16]
