"""ADR-039: một thang PWM 100–200 (100 ≈ 30 rpm, 200 ≈ 60 rpm) cho mọi điều khiển tự do và thanh Nav2."""
import math

import pytest

from mecanum_robot.control_logic import (MANUAL_PWM_MAX, MANUAL_PWM_MIN, clamp_pwm, pwm_fraction, pwm_speed_mps,
                                         pwm_to_rpm)
from mecanum_robot.kinematics import angle_pwm_to_twist, twist_to_angle_pwm


def test_range_and_rpm_mapping():
    assert (MANUAL_PWM_MIN, MANUAL_PWM_MAX) == (100, 200)
    assert pwm_to_rpm(100) == pytest.approx(30.0)
    assert pwm_to_rpm(150) == pytest.approx(45.0)
    assert pwm_to_rpm(200) == pytest.approx(60.0)
    assert pwm_to_rpm(255) == pytest.approx(60.0) and pwm_to_rpm(60) == pytest.approx(30.0)
    assert clamp_pwm(0) == 0 and clamp_pwm(-5) == 0 and clamp_pwm(80) == 100 and clamp_pwm(230) == 200
    assert pwm_fraction(0) == 0.0


def test_keyboard_auto_and_mit_speed_follow_scale():
    vmax = 60.0 * 2 * math.pi * 0.040 / 60.0
    vx, vy = angle_pwm_to_twist(0.0, 100, vmax)
    assert vx == pytest.approx(vmax / 2) and vy == pytest.approx(0.0, abs=1e-12)
    vx, vy = angle_pwm_to_twist(90.0, 200, vmax)
    assert vy == pytest.approx(-vmax)                                    # 90° = sang phải ⇒ -y
    assert angle_pwm_to_twist(0.0, 0, vmax) == (0.0, -0.0) or angle_pwm_to_twist(0.0, 0, vmax)[0] == 0.0
    angle, pwm = twist_to_angle_pwm(vmax * 0.75, 0.0, vmax)
    assert angle == pytest.approx(0.0) and pwm == 150
    assert pwm_speed_mps(200, vmax) == pytest.approx(vmax)
