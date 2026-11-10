import pytest

from mecanum_robot.motor_polarity_store import (
    DEFAULT_MOTOR_POLARITY,
    load_motor_polarity,
    save_motor_polarity,
    validate_motor_polarity,
)


def test_motor_polarity_round_trips(tmp_path):
    path = tmp_path / "motor.json"
    expected = (1, -1, -1, 1)
    assert save_motor_polarity(expected, path) == expected
    assert load_motor_polarity(path) == expected


def test_invalid_motor_polarity_falls_back(tmp_path):
    path = tmp_path / "motor.json"
    path.write_text('{"motor_polarity": [1, 0, 1, -1]}', encoding="utf-8")
    assert load_motor_polarity(path) == DEFAULT_MOTOR_POLARITY
    with pytest.raises(ValueError):
        validate_motor_polarity((1, 0, 1, -1))
