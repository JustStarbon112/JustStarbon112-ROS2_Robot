import json

import pytest

from mecanum_robot.encoder_store import (
    DEFAULT_ENCODER_CPR,
    delete_encoder_cpr,
    load_encoder_cpr,
    save_encoder_cpr,
    validate_encoder_cpr,
)
from mecanum_robot.kinematics import (
    angle_pwm_to_twist,
    body_to_wheel_mps,
    encoder_deltas_to_wheel_mps,
    wheel_mps_to_body,
)


def test_saved_encoder_cpr_round_trips(tmp_path):
    path = tmp_path / "settings" / "encoder.json"
    expected = (1084.5, 1083.0, 1066.25, 1088.0)
    assert save_encoder_cpr(expected, path) == expected
    assert load_encoder_cpr(path) == expected
    assert json.loads(path.read_text())["encoder_counts_per_wheel_rev"] == list(expected)


def test_current_cpr_calibration_maps_one_revolution_to_same_distance():
    from math import pi

    from mecanum_robot.encoder_store import DEFAULT_ENCODER_CPR

    wheel_diameter_m = 0.080
    wheel_speeds = encoder_deltas_to_wheel_mps(
        DEFAULT_ENCODER_CPR, DEFAULT_ENCODER_CPR, wheel_diameter_m, dt=1.0
    )
    assert wheel_speeds == pytest.approx([pi * wheel_diameter_m] * 4)


@pytest.mark.parametrize("angle", (0, 45, 90, 135, 180, 225, 270, 315))
def test_cpr_calibration_preserves_all_eight_commanded_directions(angle):
    from math import pi

    dt = 0.1
    diameter = 0.080
    twist = angle_pwm_to_twist(angle, pwm=160, max_speed=0.30)
    target_wheel_speeds = body_to_wheel_mps(*twist, 0.0, 0.237958, 0.209557)
    counts = [
        speed * dt * cpr / (pi * diameter)
        for speed, cpr in zip(target_wheel_speeds, DEFAULT_ENCODER_CPR)
    ]
    measured_wheel_speeds = encoder_deltas_to_wheel_mps(
        counts, DEFAULT_ENCODER_CPR, diameter, dt
    )
    recovered_twist = wheel_mps_to_body(measured_wheel_speeds, 0.237958, 0.209557)
    assert recovered_twist == pytest.approx((*twist, 0.0), abs=1e-8)


def test_missing_or_invalid_file_uses_fallback(tmp_path):
    path = tmp_path / "missing.json"
    assert load_encoder_cpr(path) == DEFAULT_ENCODER_CPR
    path.write_text('{"encoder_counts_per_wheel_rev": [1, 2]}')
    assert load_encoder_cpr(path) == DEFAULT_ENCODER_CPR


@pytest.mark.parametrize("values", [(1, 2, 3, 4), (100, 100, float("nan"), 100), (1, 2, 3)])
def test_invalid_cpr_is_rejected(values):
    with pytest.raises(ValueError):
        validate_encoder_cpr(values)


def test_delete_removes_custom_override(tmp_path):
    path = tmp_path / "encoder.json"
    save_encoder_cpr((1000, 1001, 1002, 1003), path)
    delete_encoder_cpr(path)
    assert not path.exists()
    assert load_encoder_cpr(path) == DEFAULT_ENCODER_CPR
