import math

import pytest

from mecanum_robot.drive_correction import (
    HeadingHold,
    WheelTrimLearner,
    wrap_radians,
)
from mecanum_robot.wheel_trim_store import (
    DEFAULT_WHEEL_TRIM,
    load_wheel_trim,
    save_wheel_trim,
    validate_wheel_trim,
)


def test_wrap_radians_takes_shortest_path():
    assert wrap_radians(math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
    assert wrap_radians(-math.pi - 0.1) == pytest.approx(math.pi - 0.1)
    assert wrap_radians(0.25) == pytest.approx(0.25)


def test_heading_hold_disengaged_returns_zero():
    hold = HeadingHold(kp=2.0, ki=0.0, kd=0.0, deadband_rad=0.0)
    assert not hold.engaged
    assert hold.update(1.0, 0.02) == 0.0


def test_heading_hold_engage_release_cycle():
    hold = HeadingHold()
    hold.engage(0.5)
    assert hold.engaged and hold.target_yaw == pytest.approx(0.5)
    hold.release()
    assert not hold.engaged
    assert hold.update(0.5, 0.02) == 0.0


def test_heading_hold_left_drift_gets_right_correction():
    # The robot yawed counter-clockwise past the held heading (yaw grew);
    # the correction must be a right turn (negative wz).
    hold = HeadingHold(kp=1.0, ki=0.0, kd=0.0, deadband_rad=0.0)
    hold.engage(0.0)
    correction = hold.update(+0.2, 0.02)
    assert correction == pytest.approx(-0.2)


def test_heading_hold_right_drift_gets_left_correction():
    hold = HeadingHold(kp=1.0, ki=0.0, kd=0.0, deadband_rad=0.0)
    hold.engage(0.0)
    assert hold.update(-0.15, 0.02) == pytest.approx(+0.15)


def test_heading_hold_wraps_across_pi():
    # From -3 rad to +3 rad the shortest correction path is -0.28 rad, not a
    # full 6-rad swing the wrong way around.
    hold = HeadingHold(kp=1.0, ki=0.0, kd=0.0, deadband_rad=0.0)
    hold.engage(3.0)
    correction = hold.update(-3.0, 0.02)
    assert correction == pytest.approx(6.0 - 2.0 * math.pi)
    assert correction < 0.0


def test_heading_hold_deadband_silences_small_error():
    hold = HeadingHold(kp=5.0, ki=0.0, kd=0.0, deadband_rad=math.radians(1.0))
    hold.engage(0.0)
    assert hold.update(math.radians(0.5), 0.02) == 0.0
    # ... but a larger error still corrects.
    assert hold.update(math.radians(3.0), 0.02) != 0.0


def test_heading_hold_output_is_clamped():
    hold = HeadingHold(
        kp=10.0, ki=0.0, kd=0.0,
        max_correction_rad_s=0.5, deadband_rad=0.0,
    )
    hold.engage(0.0)
    assert hold.update(1.0, 0.02) == pytest.approx(-0.5)


def test_heading_hold_integral_winds_down_limited():
    hold = HeadingHold(
        kp=0.0, ki=10.0, kd=0.0,
        max_correction_rad_s=10.0, deadband_rad=0.0, integral_limit=0.2,
    )
    hold.engage(0.0)
    for _ in range(500):
        correction = hold.update(1.0, 0.02)
    assert abs(correction) <= 10.0 * 0.2 + 1e-9


def test_heading_hold_zero_dt_is_safe():
    hold = HeadingHold(kp=1.0, ki=1.0, kd=1.0, deadband_rad=0.0)
    hold.engage(0.0)
    value = hold.update(0.1, 0.0)
    assert math.isfinite(value)


def test_heading_hold_reengage_resets_integral():
    hold = HeadingHold(kp=0.0, ki=1.0, kd=0.0, deadband_rad=0.0)
    hold.engage(0.0)
    for _ in range(50):
        hold.update(1.0, 0.02)
    hold.engage(0.0)  # new translation: history must not leak across
    assert hold.update(0.0, 0.02) == 0.0


# ---- WheelTrimLearner ----

def run_learner(learner, target, measured, duration=3.0, dt=0.1):
    """Drive the learner with a steady stream of identical samples."""
    result = None
    now = 0.0
    end = duration
    while now <= end:
        updated = learner.update(target, measured, now)
        if updated is not None:
            result = updated
        now += dt
    return result


def test_trim_learner_idle_on_stopped_command():
    learner = WheelTrimLearner()
    assert learner.update([0.0] * 4, [0.0] * 4, 0.0) is None
    assert learner.trim == [0, 0, 0, 0]


def test_trim_learner_ignores_diagonal_split_command():
    # A 45-degree diagonal legitimately commands FL/RR near zero, so the
    # magnitudes are not comparable and nothing may be learned.
    learner = WheelTrimLearner()
    assert run_learner(learner, [60.0, 60.0, 0.0, 0.0], [52.0, 60.0, 0.0, 0.0]) is None
    assert learner.trim == [0, 0, 0, 0]


def test_trim_learner_ignores_spread_command():
    learner = WheelTrimLearner(max_spread_ratio=0.05)
    assert run_learner(learner, [60.0, 55.0, 60.0, 60.0], [60.0, 55.0, 60.0, 60.0]) is None


def test_trim_learner_slow_wheel_gets_positive_trim():
    learner = WheelTrimLearner()
    updated = run_learner(learner, [60.0] * 4, [52.0, 60.0, 60.0, 60.0])
    assert updated is not None
    assert updated[0] > 0          # slow wheel biased up
    assert updated[1] == 0         # peer mean moves the others down only
    assert learner.relative_error[0] < 0.0


def test_trim_learner_fast_wheel_gets_negative_trim():
    learner = WheelTrimLearner()
    updated = run_learner(learner, [60.0] * 4, [68.0, 60.0, 60.0, 60.0])
    assert updated is not None
    assert updated[0] < 0
    assert learner.relative_error[0] > 0.0


def test_trim_learner_uses_command_direction():
    # Same physical shortfall on a backward-commanded wheel (negative target)
    # must still produce a positive trim.
    learner = WheelTrimLearner()
    updated = run_learner(learner, [-60.0] * 4, [-52.0, -60.0, -60.0, -60.0])
    assert updated is not None
    assert updated[0] > 0


def test_trim_learner_never_learns_from_equal_tracking():
    learner = WheelTrimLearner()
    assert run_learner(learner, [60.0] * 4, [60.0] * 4) is None
    assert learner.trim == [0, 0, 0, 0]


def test_trim_learner_common_mode_error_is_left_to_pid():
    # All wheels equally slow: relative error is zero, so per-wheel trim must
    # not move - common-mode is the PID/CCC's job, not per-wheel bias.
    learner = WheelTrimLearner()
    assert run_learner(learner, [60.0] * 4, [54.0] * 4) is None
    assert learner.trim == [0, 0, 0, 0]


def test_trim_learner_requires_sustained_disagreement():
    # A single transient sample must never teach anything.
    learner = WheelTrimLearner()
    assert learner.update([60.0] * 4, [52.0, 60.0, 60.0, 60.0], 0.0) is None
    assert learner.trim == [0, 0, 0, 0]


def test_trim_learner_agreement_resets_pending_window():
    learner = WheelTrimLearner(qualify_time_s=0.5)
    learner.update([60.0] * 4, [52.0, 60.0, 60.0, 60.0], 0.0)
    # Perfect tracking in between must clear the pending disagreement.
    learner.update([60.0] * 4, [60.0] * 4, 0.2)
    result = learner.update([60.0] * 4, [52.0, 60.0, 60.0, 60.0], 0.3)
    assert result is None  # window restarted at 0.3, not yet qualified
    assert run_learner(learner, [60.0] * 4, [52.0, 60.0, 60.0, 60.0], duration=1.5) is not None


def test_trim_learner_clamps_at_max_trim():
    learner = WheelTrimLearner(max_trim=2, step=1)
    updated = run_learner(learner, [60.0] * 4, [50.0, 60.0, 60.0, 60.0])
    assert updated is not None
    assert learner.trim[0] <= 2
    assert learner.trim[1] >= -2


def test_trim_learner_rejects_bad_shapes_and_nan():
    learner = WheelTrimLearner()
    assert learner.update([60.0, 60.0], [60.0, 60.0], 0.0) is None
    assert learner.update([60.0] * 4, [float("nan")] * 4, 0.0) is None
    assert learner.update("bad", [60.0] * 4, 0.0) is None


def test_trim_learner_set_trims_validates_and_keeps_operator_range():
    learner = WheelTrimLearner(max_trim=50)
    # Operator/dashboard trims may use the firmware's full +/-100 range;
    # the conservative max_trim only bounds what the learner itself writes.
    assert learner.set_trims([99, -99, 5, 0]) == [99, -99, 5, 0]
    assert learner.set_trims([999, -999, 5, 0]) == [100, -100, 5, 0]
    assert learner.set_trims([1, 2]) == [100, -100, 5, 0]  # wrong length ignored
    learner.reset()
    assert learner.trim == [0, 0, 0, 0]
    assert learner.relative_error == [0.0, 0.0, 0.0, 0.0]


def test_trim_learner_learning_stays_within_max_trim():
    learner = WheelTrimLearner(max_trim=2, step=1)
    learner.set_trims([1, 1, 1, 1])  # even starting from a positive base...
    updated = run_learner(learner, [60.0] * 4, [50.0, 60.0, 60.0, 60.0])
    assert updated is not None
    assert learner.trim[0] <= 2  # ... learning cannot push past max_trim


# ---- wheel_trim_store ----

def test_wheel_trim_round_trips(tmp_path):
    target = tmp_path / "trim.json"
    save_wheel_trim([3, -2, 5, 0], target)
    assert load_wheel_trim(target) == (3, -2, 5, 0)


def test_wheel_trim_values_are_clamped_to_firmware_range():
    assert validate_wheel_trim([120, -150, 0, 7]) == (100, -100, 0, 7)


def test_missing_or_invalid_trim_file_falls_back(tmp_path):
    assert load_wheel_trim(tmp_path / "missing.json") == DEFAULT_WHEEL_TRIM
    broken = tmp_path / "broken.json"
    broken.write_text("{not json", encoding="utf-8")
    assert load_wheel_trim(broken) == DEFAULT_WHEEL_TRIM


def test_invalid_trim_shape_is_rejected(tmp_path):
    with pytest.raises(ValueError):
        validate_wheel_trim([1, 2, 3])
