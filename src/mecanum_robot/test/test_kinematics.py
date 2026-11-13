import math

import pytest

from mecanum_robot.kinematics import (
    YAW_KINEMATIC_SCALE,
    angle_pwm_to_twist,
    body_to_wheel_mps,
    body_to_wheel_rpm,
    wheel_mps_to_body,
)
from mecanum_robot.mpu6050_node import low_pass_alpha


@pytest.mark.parametrize(
    "twist",
    [
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.35, -0.22, 0.7),
    ],
)
def test_forward_inverse_roundtrip(twist):
    wheels = body_to_wheel_mps(*twist, wheelbase=0.237958, track_width=0.300)
    actual = wheel_mps_to_body(wheels, wheelbase=0.237958, track_width=0.300)
    assert actual == pytest.approx(twist)


def test_right_translation_matches_mechanical_signs():
    # ROS right (vy < 0) is the inverse of the left wheel pattern.
    assert body_to_wheel_mps(0, -1, 0, 0.24, 0.30) == [1, -1, -1, 1]


def test_rotation_uses_half_length_plus_half_width():
    # (L + W) / 2, times the measured on-floor yaw correction factor.
    k = 0.27 * YAW_KINEMATIC_SCALE
    values = body_to_wheel_mps(0, 0, 1, 0.24, 0.30)
    assert values == pytest.approx([-k, k, -k, k])


def test_inverse_kinematics_limits_all_wheels_to_60_rpm():
    rpm = body_to_wheel_rpm(
        vx=0.30,
        vy=0.20,
        wz=1.0,
        wheelbase=0.237958,
        track_width=0.209557,
        wheel_radius=0.040,
        max_rpm=60.0,
    )
    assert max(abs(value) for value in rpm) == pytest.approx(60.0)
    # All wheels must retain a common scale factor; saturation must not alter
    # the requested Mecanum direction.
    raw = body_to_wheel_mps(0.30, 0.20, 1.0, 0.237958, 0.209557)
    nonzero_ratios = [rpm_value / speed for rpm_value, speed in zip(rpm, raw) if abs(speed) > 1e-9]
    assert nonzero_ratios == pytest.approx([nonzero_ratios[0]] * len(nonzero_ratios))


def test_imu_low_pass_is_sample_rate_independent():
    one_step = low_pass_alpha(3.0, 0.02)
    two_half_steps = 1.0 - (1.0 - low_pass_alpha(3.0, 0.01)) ** 2
    assert one_step == pytest.approx(two_half_steps)
    assert 0.0 < one_step < 1.0


@pytest.mark.parametrize(
    "angle,expected_signs",
    [
        (0, (1, 1, 1, 1)),
        (45, (1, 0, 0, 1)),
        (90, (1, -1, -1, 1)),
        (135, (0, -1, -1, 0)),
        (180, (-1, -1, -1, -1)),
        (225, (-1, 0, 0, -1)),
        (270, (-1, 1, 1, -1)),
        (315, (0, 1, 1, 0)),
    ],
)
def test_manual_eight_direction_wheel_pattern(angle, expected_signs):
    vx, vy = angle_pwm_to_twist(angle, 180, 1.0)
    wheel_speeds = body_to_wheel_mps(vx, vy, 0, 0.237958, 0.209557)
    signs = tuple(0 if abs(value) < 1e-9 else (1 if value > 0 else -1) for value in wheel_speeds)
    assert signs == expected_signs


def test_manual_right_is_pure_lateral_translation_not_turning():
    vx, vy = angle_pwm_to_twist(90, 180, 1.0)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy < 0.0  # Right in this ROS body convention.
    assert wheel_mps_to_body(
        body_to_wheel_mps(vx, vy, 0.0, 0.237958, 0.209557),
        0.237958,
        0.209557,
    ) == pytest.approx((0.0, vy, 0.0))
