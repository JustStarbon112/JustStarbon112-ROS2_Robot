"""Pure math checks for the 8-direction calibration helper functions."""

from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts"))

import calibrate_mecanum_8_directions as cal  # noqa: E402


def test_spread_uses_encoder_cpr_not_raw_counts():
    # Same physical travel, different CPR: raw counts differ by ~4.5 % but
    # counts/CPR are equal.  This guards the old false 5 % warning.
    row = {
        "direction": "forward",
        "command_signs_FL_FR_RL_RR": [1, 1, 1, 1],
        "encoder_delta_FL_FR_RL_RR": [10484, 10761, 10960, 10480],
        "encoder_cpr_FL_FR_RL_RR": [1048.4, 1076.1, 1096.0, 1048.0],
    }
    summary = cal.active_travel_spread_pct([row])
    assert summary["worst_spread_pct"] < 0.01


def test_spread_reports_worst_direction():
    rows = [
        {
            "direction": "ok",
            "command_signs_FL_FR_RL_RR": [1, 1, 1, 1],
            "encoder_delta_FL_FR_RL_RR": [100, 100, 100, 100],
            "encoder_cpr_FL_FR_RL_RR": [100, 100, 100, 100],
        },
        {
            "direction": "bad",
            "command_signs_FL_FR_RL_RR": [1, 1, 1, 1],
            "encoder_delta_FL_FR_RL_RR": [100, 100, 100, 120],
            "encoder_cpr_FL_FR_RL_RR": [100, 100, 100, 100],
        },
    ]
    summary = cal.active_travel_spread_pct(rows)
    assert summary["worst_direction"] == "bad"
    assert summary["worst_spread_pct"] > 2.0


def test_pwm_balance_puts_slowest_wheel_at_ceiling():
    rows = [{
        "direction": "forward",
        "command_signs_FL_FR_RL_RR": [1, 1, 1, 1],
        "commanded_pwm_FL_FR_RL_RR": [200, 180, 200, 190],
        "encoder_delta_FL_FR_RL_RR": [16000, 12000, 16000, 15000],
        "encoder_cpr_FL_FR_RL_RR": [1000, 1000, 1000, 1000],
    }]
    commands, rates = cal.derive_pwm_balance(rows, 200)
    assert max(commands) == 200
    # FR has the lowest travel/PWM, so it must get the full ceiling.
    assert commands[1] == 200
    assert all(value > 0 for value in rates)
    assert all(1 <= value <= 200 for value in commands)
