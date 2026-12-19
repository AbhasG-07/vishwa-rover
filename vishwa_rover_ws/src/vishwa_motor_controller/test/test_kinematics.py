import math

import pytest

from vishwa_motor_controller.kinematics import (
    ConfigError,
    DriveConfig,
    SkidSteerKinematics,
    VelocityRamp,
)

BASE = {
    "wheel_radius_m": 0.10,
    "track_width_m": 0.60,
    "skid_steer_track_scale": 1.0,
    "wheel_sides": [0, 0, 0, 1, 1, 1],
    "motor_polarity": [1, 1, 1, 1, 1, 1],
    "max_wheel_rpm": 100.0,
    "max_linear_velocity_mps": 0.5,
    "max_angular_velocity_radps": 0.8,
    "max_linear_accel_mps2": 0.5,
    "max_linear_decel_mps2": 0.8,
    "max_angular_accel_radps2": 1.0,
    "max_angular_decel_radps2": 1.5,
    "max_duty_permille": 900,
    "cmd_linear_deadband_mps": 0.005,
    "cmd_angular_deadband_radps": 0.005,
}


def make_kinematics(**overrides):
    params = dict(BASE)
    params.update(overrides)
    return SkidSteerKinematics(DriveConfig.from_params(params))


def test_forward_maps_all_six_wheels_equally():
    k = make_kinematics()
    rpm, duty, mask = k.motor_targets(0.3, 0.0)
    expected = 0.3 * 60.0 / (2.0 * math.pi * 0.10)
    assert mask == 0x3F
    assert all(math.isclose(r, expected, rel_tol=1e-9) for r in rpm)
    assert all(d == round(expected / 100.0 * 900) for d in duty)


def test_rotate_left_makes_left_slower_and_right_faster():
    k = make_kinematics()
    rpm, _, _ = k.motor_targets(0.0, 0.4)
    assert rpm[:3] == pytest.approx([-rpm[3]] * 3)
    assert all(v < 0 for v in rpm[:3])
    assert all(v > 0 for v in rpm[3:])


def test_turn_left_forward_arc():
    k = make_kinematics()
    rpm, _, _ = k.motor_targets(0.3, 0.4)
    assert all(0 < rpm[i] < rpm[i + 3] for i in range(3))


def test_rotate_in_place_left_right():
    k = make_kinematics()
    left_ccw, _, _ = k.motor_targets(0.0, 0.5)
    right_cw, _, _ = k.motor_targets(0.0, -0.5)
    assert left_ccw[0] < 0 < left_ccw[3]
    assert right_cw[0] > 0 > right_cw[3]
    assert left_ccw == pytest.approx([-v for v in right_cw])


def test_zero_command_disables_all_motors():
    k = make_kinematics()
    rpm, duty, mask = k.motor_targets(0.0, 0.0)
    assert rpm == [0.0] * 6 and duty == [0] * 6 and mask == 0


def test_wheel_rpm_saturation_preserves_ratio():
    k = make_kinematics(max_linear_velocity_mps=1.0, max_angular_velocity_radps=2.0, max_wheel_rpm=30.0)
    rpm, _, _ = k.motor_targets(1.0, 2.0)
    assert max(abs(r) for r in rpm) == pytest.approx(30.0)
    assert 0 < rpm[0] < rpm[3]


def test_custom_mapping_and_polarity():
    # Four-motor style example: left = indices 0,2; right = 1,3; channels 4,5 unused
    k = make_kinematics(
        wheel_sides=[0, 1, 0, 1, 0, 1],
        motor_polarity=[-1, 1, -1, 1, 1, -1],
    )
    rpm, duty, mask = k.motor_targets(0.2, 0.0)
    assert rpm[0] < 0 and rpm[2] < 0 and rpm[4] > 0
    assert rpm[1] > 0 and rpm[3] > 0 and rpm[5] < 0
    assert all(abs(v) > 0 for v in rpm)
    assert mask == 0x3F
    assert duty[0] < 0 and duty[1] > 0


def test_configuration_validation_rejects_placeholders():
    k = make_kinematics()
    assert k.wheel_rpm(0.0, 0.0) == [0.0] * 6
    with pytest.raises(ConfigError):
        make_kinematics(wheel_radius_m=0.0)
    with pytest.raises(ConfigError):
        make_kinematics(wheel_sides=[0, 0, 0])
    with pytest.raises(ConfigError):
        make_kinematics(motor_polarity=[1, 1, 1, 1, 1, 2])
    with pytest.raises(ConfigError):
        make_kinematics(wheel_sides=[0, 0, 0, 0, 0, 0])
    with pytest.raises(ConfigError):
        make_kinematics(max_duty_permille=1001)


def test_clamp_and_deadband():
    k = make_kinematics()
    assert k.clamp_command(99.0, -99.0) == (0.5, -0.8)
    assert k.clamp_command(0.001, 0.001) == (0.0, 0.0)
    assert k.clamp_command(float("nan"), 0.2) == (0.0, 0.0)


def test_acceleration_and_deceleration_limits():
    cfg = DriveConfig.from_params(BASE)
    ramp = VelocityRamp(cfg, immediate_zero_on_zero=False)
    # Accelerate: 0.5 m/s^2 for 0.1 s => 0.05 m/s
    v, w = ramp.step(0.4, 0.8, 0.1)
    assert v == pytest.approx(0.05) and w == pytest.approx(0.10)
    # Keep accelerating toward limits
    for _ in range(100):
        v, w = ramp.step(0.4, 0.8, 0.1)
    assert v == pytest.approx(0.4) and w == pytest.approx(0.8)
    # Reduce linearly using deceleration limit 0.8 m/s^2: 0.08 per 0.1 s
    v, _ = ramp.step(0.1, 0.8, 0.1)
    assert v == pytest.approx(0.32)
    # Angular decel 1.5 rad/s^2 -> 0.15 per 0.1 s
    _, w = ramp.step(0.1, 0.5, 0.1)
    assert w == pytest.approx(0.65)


def test_zero_command_is_immediately_zero_by_default():
    cfg = DriveConfig.from_params(BASE)
    ramp = VelocityRamp(cfg, immediate_zero_on_zero=True)
    for _ in range(20):
        v, w = ramp.step(0.4, 0.8, 0.1)
    assert v > 0 and w > 0
    assert ramp.step(0.0, 0.0, 0.01) == (0.0, 0.0)
    # Linear zero, angular still commanded: linear stops immediately, angular ramps.
    ramp.reset()
    for _ in range(20):
        ramp.step(0.4, 0.8, 0.1)
    v, w = ramp.step(0.0, 0.8, 0.1)
    assert v == 0.0 and w == pytest.approx(0.8)


def test_odometry_from_feedback_and_integration():
    k = make_kinematics()
    rpm = 0.2 * 60.0 / (2.0 * math.pi * 0.10)
    twist = k.body_twist_from_feedback([rpm] * 6, 0x3F)
    assert twist == pytest.approx((0.2, 0.0))
    x, y, yaw = k.integrate_odometry(0.0, 0.0, 0.0, twist[0], twist[1], 1.0)
    assert x == pytest.approx(0.2) and y == pytest.approx(0.0) and yaw == pytest.approx(0.0)

    # Left wheels slower than right => CCW positive yaw for forward motion.
    left = 10.0
    right = 20.0
    twist = k.body_twist_from_feedback([left, left, left, right, right, right], 0x3F)
    assert twist[1] > 0


def test_odometry_requires_valid_encoder_on_both_sides():
    k = make_kinematics()
    assert k.body_twist_from_feedback([0] * 6, 0) is None
    assert k.body_twist_from_feedback([0] * 6, 0x07) is None  # right side has no valid encoder
    assert k.body_twist_from_feedback([0] * 6, 0x38) is None  # left side has no valid encoder
    twist = k.body_twist_from_feedback([-20, -20, -20, 20, 0, 0], 0x0B)  # one valid encoder per side
    assert twist is not None and twist[0] == pytest.approx(0.0) and twist[1] > 0


def test_odometry_polarity_and_partial_encoders():
    k = make_kinematics(motor_polarity=[-1, 1, 1, 1, 1, 1])
    rpm = 0.1 * 60.0 / (2.0 * math.pi * 0.10)
    # Motor 0 is mounted inverted: a forward command produces -rpm feedback.
    valid = 0x3F
    twist = k.body_twist_from_feedback([-rpm, rpm, rpm, rpm, rpm, rpm], valid)
    assert twist == pytest.approx((0.1, 0.0))
    assert k.body_twist_from_feedback([-rpm, 0, 0, rpm, 0, 0], 0x09) == pytest.approx((0.1, 0.0))


def test_midpoint_rotation_integration():
    k = make_kinematics()
    x, y, yaw = k.integrate_odometry(0.0, 0.0, 0.0, 0.0, math.pi / 2.0, 1.0)
    assert x == pytest.approx(0.0) and y == pytest.approx(0.0) and yaw == pytest.approx(math.pi / 2.0)
