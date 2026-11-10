"""Unit tests for the encoder+IMU motion validator (wheel-spin detection)."""

import pytest

from mecanum_robot.motion_validator import MotionAssessment, MotionValidator


def make_validator(**overrides):
    params = dict(
        enabled=True,
        manual_only=True,
        translation_threshold_mps=0.05,
        rotation_threshold_rad_s=0.08,
        accel_threshold_mps2=0.18,
        gyro_threshold_rad_s=0.06,
        slip_debounce_s=0.6,
    )
    params.update(overrides)
    return MotionValidator(**params)


def update(v, *, now, mode="MANUAL", vx=0.0, vy=0.0, wz=0.0,
           accel=0.0, gyro=0.0, imu=True):
    return v.update(
        now=now, mode=mode, vx=vx, vy=vy, wz=wz,
        imu_dynamic_accel=accel, imu_gyro_z=gyro, imu_available=imu,
    )


def test_state_property_maps_flags():
    assert MotionAssessment(True, False, False, "x", 0.1, 0.0, True).state == "moving"
    assert MotionAssessment(True, True, True, "x", 0.1, 0.0, False).state == "slip"
    assert MotionAssessment(False, False, False, "x", 0.0, 0.0, False).state == "idle"


def test_stationary_wheels_never_gate():
    v = make_validator()
    a = update(v, now=0.0, vx=0.0, vy=0.0, wz=0.0)
    assert a.moving is False and a.gated is False and a.reason == "stationary"


def test_real_motion_corroborated_by_imu():
    v = make_validator()
    a = update(v, now=0.0, vx=0.20, accel=0.9)
    assert a.moving is True and a.slip is False and a.gated is False
    assert a.reason == "imu_motion"


def test_rotation_corroborated_by_gyro():
    v = make_validator()
    a = update(v, now=0.0, wz=0.5, gyro=0.5)
    assert a.moving is True and a.gated is False and a.reason == "imu_motion"


def test_wheels_spin_imu_still_gates_only_after_debounce():
    v = make_validator()
    # Wheels report motion while the chassis stays quiet -> grace window first.
    early = update(v, now=0.0, vx=0.30, accel=0.02, gyro=0.0)
    assert early.gated is False and early.reason == "grace"
    still = update(v, now=0.59, vx=0.30, accel=0.02)
    assert still.gated is False
    gated = update(v, now=0.61, vx=0.30, accel=0.02)
    assert gated.slip is True and gated.gated is True and gated.moving is False
    assert gated.reason == "wheels_spin_imu_still"


def test_quiet_window_resets_when_imu_wakes_up():
    v = make_validator()
    update(v, now=0.0, vx=0.30, accel=0.01)
    update(v, now=0.4, vx=0.30, accel=0.01)
    # A genuine bump/vibration resets the quiet window...
    active = update(v, now=0.5, vx=0.30, accel=1.2)
    assert active.reason == "imu_motion" and active.gated is False
    # ...so the debounce must restart from scratch.
    quiet_again = update(v, now=0.6, vx=0.30, accel=0.01)
    assert quiet_again.gated is False
    assert update(v, now=1.15, vx=0.30, accel=0.01).gated is False
    assert update(v, now=1.25, vx=0.30, accel=0.01).gated is True


def test_gate_clears_when_wheels_stop():
    v = make_validator()
    update(v, now=0.0, vx=0.30, accel=0.02)
    assert update(v, now=0.7, vx=0.30, accel=0.02).gated is True
    stopped = update(v, now=0.8, vx=0.0, accel=0.02)
    assert stopped.gated is False and stopped.reason == "stationary"


def test_manual_only_excludes_other_modes():
    v = make_validator(manual_only=True)
    for mode in ("AUTO", "NAV", "STOP"):
        a = update(v, now=0.0, mode=mode, vx=0.30, accel=0.01)
        assert a.gated is False and a.reason == "mode_excluded" and a.moving is True


def test_manual_only_false_gates_every_mode():
    v = make_validator(manual_only=False)
    update(v, now=0.0, mode="NAV", vx=0.30, accel=0.01)
    a = update(v, now=0.7, mode="NAV", vx=0.30, accel=0.01)
    assert a.gated is True


def test_disabled_guard_never_gates():
    v = make_validator(enabled=False)
    update(v, now=0.0, vx=0.30, accel=0.01)
    a = update(v, now=5.0, vx=0.30, accel=0.01)
    assert a.gated is False and a.reason == "guard_disabled"


def test_missing_imu_is_never_gated():
    v = make_validator()
    update(v, now=0.0, vx=0.30, accel=0.0, imu=False)
    a = update(v, now=5.0, vx=0.30, accel=0.0, imu=False)
    assert a.gated is False and a.reason == "no_imu"


def test_reset_clears_pending_slip_window():
    v = make_validator()
    update(v, now=0.0, vx=0.30, accel=0.02)
    update(v, now=0.5, vx=0.30, accel=0.02)
    v.reset()
    # After a reset the countdown restarts, so no immediate gate.
    assert update(v, now=0.6, vx=0.30, accel=0.02).gated is False
    assert update(v, now=1.21, vx=0.30, accel=0.02).gated is True


def test_translation_threshold_boundary():
    v = make_validator(translation_threshold_mps=0.10)
    # Just below the threshold -> treated as stationary even if IMU is quiet.
    assert update(v, now=0.0, vx=0.09, accel=0.0).reason == "stationary"
    assert update(v, now=0.0, vx=0.11, accel=0.0).reason == "grace"


def test_combined_mecanum_speed_uses_hypot():
    v = make_validator(translation_threshold_mps=0.10)
    # vx=vy=0.08 -> hypot=0.113 > 0.10, so the wheels count as active.
    assert update(v, now=0.0, vx=0.08, vy=0.08, accel=0.0).reason == "grace"
