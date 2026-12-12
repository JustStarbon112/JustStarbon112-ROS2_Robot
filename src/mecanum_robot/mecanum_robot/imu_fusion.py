"""ADR-058: IMU-aided perception helpers (thuần numpy, không ROS).

Ba việc, tất cả đều *không* đổi calibration camera–LiDAR đã có:

* ``deskew_scan_ranges`` — bù chuyển động từng tia LiDAR bằng gyro Z + body twist
  trước khi SLAM/AMCL/Nav2 dùng ``/scan/local``.
* ``level_points_base`` — bỏ roll/pitch khỏi cloud camera (giữ yaw) bằng
  orientation Madgwick; dùng TF tĩnh ``base_link ← imu_link`` từ URDF.
* ``motion_quality`` — 0..1 để giảm trọng số camera/YOLO khi robot quay nhanh
  hoặc IMU cũ.

Các hàm ở đây cố tình **không raise** với dữ liệu cảm biến xấu: caller luôn có
thể fallback về dữ liệu gốc. Đây là lý do chính khiến fusion không thể làm chết
node điều khiển/depth.
"""
from __future__ import annotations

import math
from typing import Sequence

import numpy as np


def quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Quaternion (x, y, z, w) → rotation matrix 3×3. Không chuẩn hoá đầu vào."""
    x, y, z, w = float(qx), float(qy), float(qz), float(qw)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def quat_is_valid(qx: float, qy: float, qz: float, qw: float) -> bool:
    values = (qx, qy, qz, qw)
    if not all(math.isfinite(float(v)) for v in values):
        return False
    norm = math.sqrt(sum(float(v) * float(v) for v in values))
    return 1e-6 < norm < 10.0


def normalize_quat(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float, float]:
    values = np.asarray([qx, qy, qz, qw], dtype=np.float64)
    norm = float(np.linalg.norm(values))
    if not math.isfinite(norm) or norm <= 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    values = values / norm
    return tuple(float(v) for v in values)


def quat_roll_pitch_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float]:
    """Roll/pitch (độ) từ quaternion; trả (0, 0) nếu quaternion xấu."""
    if not quat_is_valid(qx, qy, qz, qw):
        return (0.0, 0.0)
    x, y, z, w = normalize_quat(qx, qy, qz, qw)
    r = quat_to_matrix(x, y, z, w)
    roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
    pitch = math.asin(max(-1.0, min(1.0, -float(r[2, 0]))))
    return (math.degrees(roll), math.degrees(pitch))


def level_points_base(
    points_base: Sequence[Sequence[float]],
    q_imu: Sequence[float],
    R_base_imu: Sequence[Sequence[float]] | None = None,
) -> np.ndarray:
    """Bỏ roll/pitch khỏi điểm trong ``base_link``, giữ yaw hiện tại.

    ``q_imu`` là orientation của ``imu_link`` trong world (Madgwick).
    ``R_base_imu`` là rotation tĩnh ``base_link ← imu_link`` (từ TF/URDF).
    Điểm trả về vẫn ở frame ``base_link`` nhưng đã level theo trọng lực.
    """
    pts = np.asarray(points_base, dtype=np.float64).reshape(-1, 3)
    if pts.size == 0:
        return pts.copy()
    if len(q_imu) != 4 or not quat_is_valid(*q_imu):
        return pts.copy()
    qx, qy, qz, qw = normalize_quat(*q_imu)
    R_w_imu = quat_to_matrix(qx, qy, qz, qw)
    if R_base_imu is None:
        R_bi = np.eye(3, dtype=np.float64)
    else:
        R_bi = np.asarray(R_base_imu, dtype=np.float64)
        if R_bi.shape not in ((3, 3), (4, 4)):
            return pts.copy()
        R_bi = R_bi[:3, :3]
    # R_w_base maps base_link vectors into the world/gravity frame.
    R_w_base = R_w_imu @ R_bi.T
    yaw = math.atan2(float(R_w_base[1, 0]), float(R_w_base[0, 0]))
    c, s = math.cos(yaw), math.sin(yaw)
    R_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    R_level = R_z.T @ R_w_base
    out = (R_level @ pts.T).T
    if not np.all(np.isfinite(out)):
        return pts.copy()
    return out


def _wrap_near(values: np.ndarray, center: float) -> np.ndarray:
    """Dịch từng góc ±2π để gần ``center`` nhất (dùng cho scan không đủ 360°)."""
    return values + 2.0 * math.pi * np.rint((center - values) / (2.0 * math.pi))


def deskew_scan_ranges(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    time_increment: float,
    gyro_z: float,
    vx: float,
    vy: float,
    range_min: float,
    range_max: float,
    *,
    lever_xy: tuple[float, float] = (0.0, 0.0),
    max_gap_factor: float = 1.5,
) -> tuple[np.ndarray, dict]:
    """Bù chuyển động từng tia của một LaserScan 2D.

    ``header.stamp`` của LaserScan là thời điểm tia đầu; tia ``i`` ở
    ``t_i = i * time_increment``. Ta đưa điểm ở ``t_i`` về khung tại tia đầu,
    rồi re-bin về đúng lưới góc cũ để SLAM/AMCL vẫn nhận cùng số tia.

    Trả ``(ranges_mới, metadata)``. Nếu dữ liệu không đủ tốt, trả bản copy
    của input và metadata có ``applied=False`` — caller không cần try/except.
    """
    arr = np.asarray(ranges, dtype=np.float64).reshape(-1)
    meta: dict = {
        "applied": False,
        "valid_ratio": 1.0,
        "yaw_span_rad": 0.0,
        "translation_span_m": 0.0,
        "invalid_after_rebin": 0,
        "reason": "",
    }
    n = int(arr.size)
    if n < 3:
        meta["reason"] = "too_few_rays"
        return arr.copy(), meta

    angle_min = float(angle_min)
    inc = float(angle_increment)
    dt_step = float(time_increment)
    gz = float(gyro_z)
    speed = math.hypot(float(vx), float(vy))
    if not all(math.isfinite(v) for v in (angle_min, inc, dt_step, gz, float(vx), float(vy))):
        meta["reason"] = "non_finite_input"
        return arr.copy(), meta
    if inc <= 1e-9 or dt_step <= 1e-9:
        meta["reason"] = "no_angle_or_time_step"
        return arr.copy(), meta
    if abs(gz) < 1e-6 and speed < 1e-6:
        meta["reason"] = "no_motion"
        return arr.copy(), meta

    idx = np.arange(n, dtype=np.float64)
    theta = angle_min + idx * inc
    valid = np.isfinite(arr) & (arr >= float(range_min)) & (arr <= float(range_max))
    meta["valid_ratio"] = float(valid.mean())
    if int(valid.sum()) < 3:
        meta["reason"] = "too_few_valid_rays"
        return arr.copy(), meta

    dt = idx[valid] * dt_step
    dtheta = gz * dt
    lx, ly = float(lever_xy[0]), float(lever_xy[1])
    # Vận tốc của tâm laser khi robot vừa tịnh tiến vừa quay quanh base_link.
    dx = float(vx) * dt - gz * ly * dt
    dy = float(vy) * dt + gz * lx * dt
    meta["yaw_span_rad"] = float(abs(gz) * (float(n - 1) * dt_step))
    meta["translation_span_m"] = float(np.max(np.hypot(dx, dy), initial=0.0))

    r = arr[valid]
    th = theta[valid]
    x = r * np.cos(th)
    y = r * np.sin(th)
    c, s = np.cos(dtheta), np.sin(dtheta)
    x0 = c * x - s * y + dx
    y0 = s * x + c * y + dy
    r0 = np.hypot(x0, y0)
    a0 = np.arctan2(y0, x0)

    full_circle = (n - 1) * inc >= 2.0 * math.pi - max_gap_factor * inc
    if full_circle:
        a0w = angle_min + np.mod(a0 - angle_min, 2.0 * math.pi)
        grid = angle_min + idx * inc
    else:
        center = angle_min + 0.5 * (n - 1) * inc
        a0w = _wrap_near(a0, center)
        grid = angle_min + idx * inc

    order = np.argsort(a0w)
    a_sorted = a0w[order]
    r_sorted = r0[order]

    if full_circle:
        a_ext = np.concatenate(([a_sorted[-1] - 2.0 * math.pi], a_sorted,
                                [a_sorted[0] + 2.0 * math.pi]))
        r_ext = np.concatenate(([r_sorted[-1]], r_sorted, [r_sorted[0]]))
    else:
        a_ext, r_ext = a_sorted, r_sorted

    out = np.interp(grid, a_ext, r_ext, left=np.inf, right=np.inf)

    # Không nội suy qua khoảng trống lớn (vùng không có tia sau khi re-bin).
    positions = np.searchsorted(a_ext, grid, side="left")
    gap_limit = max_gap_factor * inc
    for j, pos in enumerate(positions):
        if pos <= 0 or pos >= a_ext.size:
            out[j] = np.inf
        elif (a_ext[pos] - a_ext[pos - 1]) > gap_limit:
            out[j] = np.inf

    if not full_circle:
        out[(grid < a_ext[0]) | (grid > a_ext[-1])] = np.inf

    out[~np.isfinite(out) | (out < float(range_min)) | (out > float(range_max))] = np.inf
    meta["invalid_after_rebin"] = int(np.count_nonzero(~np.isfinite(out)))
    meta["applied"] = True
    meta["reason"] = "ok"
    return out, meta


def motion_quality(
    gyro_z: float,
    vx: float,
    vy: float,
    imu_age_s: float | None,
    *,
    max_imu_age_s: float = 0.20,
    gyro_full_confidence_rad_s: float = 0.15,
    gyro_zero_confidence_rad_s: float = 0.80,
    speed_full_confidence_mps: float = 0.10,
    speed_zero_confidence_mps: float = 0.35,
) -> float:
    """0..1: 1 = IMU mới, robot chậm/ít quay; 0 = IMU cũ hoặc quay nhanh."""
    if imu_age_s is None:
        return 0.0
    try:
        age = float(imu_age_s)
        gz = abs(float(gyro_z))
        speed = math.hypot(float(vx), float(vy))
    except (TypeError, ValueError):
        return 0.0
    if not all(math.isfinite(v) for v in (age, gz, speed)) or age > float(max_imu_age_s):
        return 0.0

    def falloff(value: float, full: float, zero: float) -> float:
        full, zero = float(full), float(zero)
        if zero <= full:
            return 1.0 if value <= full else 0.0
        if value <= full:
            return 1.0
        if value >= zero:
            return 0.0
        return (zero - value) / (zero - full)

    return float(min(falloff(gz, gyro_full_confidence_rad_s, gyro_zero_confidence_rad_s),
                     falloff(speed, speed_full_confidence_mps, speed_zero_confidence_mps)))
