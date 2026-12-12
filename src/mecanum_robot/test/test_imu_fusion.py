"""ADR-058: kiểm tra toán IMU deskew/level không cần ROS hay calibration mới."""
import math

import numpy as np
import pytest

from mecanum_robot.imu_fusion import (
    deskew_scan_ranges,
    level_points_base,
    motion_quality,
    quat_roll_pitch_deg,
    quat_to_matrix,
)


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_axis(axis, angle):
    s = math.sin(angle / 2.0)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2.0))


def test_level_identity_does_not_move_points():
    pts = np.array([[1.0, 2.0, 3.0], [-1.0, 0.5, 0.2]])
    out = level_points_base(pts, (0.0, 0.0, 0.0, 1.0))
    assert np.allclose(out, pts)


def test_level_removes_roll_and_pitch_but_keeps_yaw():
    roll, pitch, yaw = math.radians(10.0), math.radians(-5.0), math.radians(20.0)
    q = quat_mul(
        quat_mul(quat_axis((0, 0, 1), yaw), quat_axis((0, 1, 0), pitch)),
        quat_axis((1, 0, 0), roll),
    )
    R_w_base = quat_to_matrix(*q)
    world = np.array(
        [[0.5, -0.4, 0.0], [1.0, 0.2, 0.0], [2.0, 1.0, 0.0], [0.3, 0.8, 0.0]]
    )
    body = (R_w_base.T @ world.T).T
    out = level_points_base(body, q)
    assert np.allclose(out[:, 2], 0.0, atol=1e-9)
    # Yaw hiện tại vẫn được giữ: vector đã level là Rz(yaw)^T * world.
    c, s = math.cos(yaw), math.sin(yaw)
    expected = np.array([[c * x + s * y, -s * x + c * y, 0.0] for x, y, _ in world])
    assert np.allclose(out, expected, atol=1e-9)
    roll_deg, pitch_deg = quat_roll_pitch_deg(*q)
    assert abs(roll_deg - 10.0) < 1e-6
    assert abs(pitch_deg + 5.0) < 1e-6


def test_level_invalid_quaternion_falls_back_to_input():
    pts = np.array([[1.0, 2.0, 3.0]])
    out = level_points_base(pts, (float("nan"), 0.0, 0.0, 1.0))
    assert np.array_equal(out, pts)


def test_deskew_no_motion_returns_same_ranges():
    ranges = [1.0, 1.1, float("inf"), 2.0, 2.1]
    out, meta = deskew_scan_ranges(
        ranges, -1.0, 0.5, 0.01, 0.0, 0.0, 0.0, 0.05, 10.0
    )
    assert meta["applied"] is False
    assert np.allclose(out, ranges, equal_nan=True)


def test_deskew_straight_wall_while_rotating():
    """Tường x=2 m, robot quay 0.5 rad/s; sau deskew tường phải thẳng lại."""
    n = 720
    angle_min = -math.pi
    inc = 2.0 * math.pi / n
    dt = 0.001
    w = 0.5
    idx = np.arange(n, dtype=np.float64)
    phi = angle_min + idx * inc
    yaw = w * idx * dt
    theta_world = yaw + phi
    cos_world = np.cos(theta_world)
    cos_ref = np.cos(phi)
    ranges = np.where(cos_world > 0.05, 2.0 / cos_world, np.inf)
    expected = np.where(cos_ref > 0.05, 2.0 / cos_ref, np.inf)

    out, meta = deskew_scan_ranges(
        ranges,
        angle_min,
        inc,
        dt,
        w,
        0.0,
        0.0,
        0.05,
        10.0,
    )
    assert meta["applied"] is True
    assert out.shape == ranges.shape
    mask = np.isfinite(out) & np.isfinite(expected) & (np.abs(cos_ref) > 0.25)
    assert mask.sum() > 100
    rmse = float(np.sqrt(np.mean((out[mask] - expected[mask]) ** 2)))
    assert rmse < 0.02, rmse


def test_deskew_gap_is_inf_and_length_is_preserved():
    n = 360
    inc = 2.0 * math.pi / n
    ranges = np.full(n, 2.0)
    ranges[100:160] = np.inf  # vùng không có tia
    out, meta = deskew_scan_ranges(
        ranges, -math.pi, inc, 0.001, 0.6, 0.0, 0.0, 0.05, 10.0
    )
    assert out.shape == ranges.shape
    assert meta["applied"] is True
    assert np.count_nonzero(~np.isfinite(out)) >= 50


def test_motion_quality_falls_with_stale_or_fast_motion():
    assert motion_quality(0.0, 0.0, 0.0, 0.01) == pytest.approx(1.0)
    assert motion_quality(0.0, 0.0, 0.0, 0.50) == 0.0
    assert motion_quality(1.0, 0.0, 0.0, 0.01) == 0.0
    assert motion_quality(0.0, 0.50, 0.0, 0.01) == 0.0
    assert 0.0 < motion_quality(0.4, 0.0, 0.0, 0.01) < 1.0
