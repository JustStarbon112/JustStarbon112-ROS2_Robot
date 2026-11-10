"""Tests for the per-wheel STM32 PID (``PIDW``) helpers."""

import pytest

from mecanum_robot.control_logic import (
    WHEEL_ORDER,
    parse_wheel_pid,
    wheel_pid_command,
)


def test_wheel_order_is_fl_fr_rl_rr():
    assert WHEEL_ORDER == ("FL", "FR", "RL", "RR")


def test_wheel_pid_command_formats_gains_and_uppercases_wheel():
    assert wheel_pid_command("fl", 1.5, 0.25, 0.0) == "PIDW,FL,1.50000,0.25000,0.00000"


def test_wheel_pid_command_uses_five_decimals():
    # The STM32 firmware parses floats, so keep the same 5-decimal precision as
    # the whole-vehicle ``PID`` command.
    command = wheel_pid_command("RR", 2.0, 0.1, 0.02)
    assert command == "PIDW,RR,2.00000,0.10000,0.02000"


def test_parse_wheel_pid_maps_arrays_in_order():
    data = {
        "pid_kp": [1.0, 1.1, 1.2, 1.3],
        "pid_ki": [0.1, 0.2, 0.3, 0.4],
        "pid_kd": [0.01, 0.02, 0.03, 0.04],
    }
    assert parse_wheel_pid(data) == {
        "FL": (1.0, 0.1, 0.01),
        "FR": (1.1, 0.2, 0.02),
        "RL": (1.2, 0.3, 0.03),
        "RR": (1.3, 0.4, 0.04),
    }


@pytest.mark.parametrize(
    "data",
    [
        {},
        {"pid_kp": [1.0, 1.0, 1.0, 1.0]},  # missing ki/kd
        {"pid_kp": [1.0, 1.0], "pid_ki": [0.0, 0.0], "pid_kd": [0.0, 0.0]},  # wrong length
    ],
)
def test_parse_wheel_pid_returns_none_for_incomplete_frames(data):
    assert parse_wheel_pid(data) is None


def test_parse_wheel_pid_tolerates_non_numeric_values():
    data = {"pid_kp": ["x", 0, 0, 0], "pid_ki": [0, 0, 0, 0], "pid_kd": [0, 0, 0, 0]}
    assert parse_wheel_pid(data) is None
