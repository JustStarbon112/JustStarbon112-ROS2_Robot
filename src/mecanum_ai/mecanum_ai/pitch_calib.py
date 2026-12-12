"""Ước lượng góc ngóc/cúi (pitch) của camera — thứ LiDAR 2D không đo được (ADR-014 giả định 0).

Cách đo (giống tinh thần ADR-014: số đo thật, không nút trong dashboard):
đặt một thùng có **mép trên nằm ngang, chiều cao đã biết** ở giữa, cách robot 0.5–1.5 m.
LiDAR cho khoảng cách mặt trước thùng; ảnh cho hàng pixel của mép trên ⇒ hình học ra pitch.

Quy ước: ``pitch_up`` > 0 là camera NGÓC LÊN. Pitch ROS (rpy[1]) = −pitch_up.
Thuần numpy/OpenCV, có test.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import cv2
import numpy as np


def pitch_up_from_edge(v_edge: float, edge_height_m: float, edge_forward_m: float,
                       camera_height_m: float, fy: float, cy: float) -> float:
    """Góc ngóc lên (rad) từ hàng pixel của một mép ngang có độ cao + khoảng cách phía trước đã biết.

    Mép ở góc ngẩng e = atan2(h − z_cam, X). Trên ảnh: v = cy − fy·tan(e − θ) ⇒ θ = e − atan((cy − v)/fy).
    """
    elevation = math.atan2(edge_height_m - camera_height_m, edge_forward_m)
    return elevation - math.atan((cy - v_edge) / fy)


@dataclass(frozen=True)
class FrontTarget:
    forward_m: float          # khoảng cách mặt trước (theo trục x base_link) tới camera
    lateral_left_m: float     # mép trái/phải theo y base_link
    lateral_right_m: float
    points: int


def front_target(points_base_xy: np.ndarray, camera_x_m: float, half_angle_deg: float = 12.0,
                 max_range_m: float = 2.0, depth_tol_m: float = 0.06) -> FrontTarget | None:
    """Cụm điểm LiDAR gần nhất ngay trước robot (mặt trước thùng)."""
    pts = np.asarray(points_base_xy, dtype=np.float64).reshape((-1, 2))
    ang = np.degrees(np.arctan2(pts[:, 1], pts[:, 0] - camera_x_m))
    rng = np.hypot(pts[:, 0] - camera_x_m, pts[:, 1])
    sel = (np.abs(ang) <= half_angle_deg) & (rng <= max_range_m) & (pts[:, 0] > camera_x_m)
    if sel.sum() < 4:
        return None
    x_front = float(np.median(np.sort(pts[sel, 0])[: max(3, int(sel.sum() * 0.3))]))
    face = sel & (np.abs(pts[:, 0] - x_front) <= depth_tol_m)
    if face.sum() < 4:
        return None
    y = pts[face, 1]
    return FrontTarget(x_front - camera_x_m, float(y.max()), float(y.min()), int(face.sum()))


def find_top_edge_row(gray: np.ndarray, u_left: float, u_right: float, v_min: int, v_max: int,
                      margin_frac: float = 0.15) -> tuple[float, float] | None:
    """Hàng pixel có cạnh ngang mạnh nhất trong dải cột của thùng (bỏ 15 % hai bên), trả (v, độ mạnh)."""
    h, w = gray.shape
    lo, hi = sorted((u_left, u_right))
    pad = (hi - lo) * margin_frac
    c0, c1 = int(max(0, lo + pad)), int(min(w, hi - pad))
    r0, r1 = int(max(1, v_min)), int(min(h - 1, v_max))
    if c1 - c0 < 8 or r1 - r0 < 4:
        return None
    sob = cv2.Sobel(cv2.GaussianBlur(gray, (5, 5), 0), cv2.CV_32F, 0, 1, ksize=3)
    profile = np.abs(sob[r0:r1, c0:c1]).mean(axis=1)
    k = int(np.argmax(profile))
    # nội suy parabol quanh đỉnh để có độ chính xác dưới 1 pixel
    if 0 < k < profile.size - 1:
        a, b, c = profile[k - 1], profile[k], profile[k + 1]
        den = a - 2 * b + c
        k = k + (0.5 * (a - c) / den if den != 0 else 0.0)
    return r0 + float(k), float(profile.max())


def lateral_to_columns(target: FrontTarget, fx: float, cx: float, yaw_rad: float) -> tuple[float, float]:
    """Cột ảnh của mép trái/phải thùng (đủ chính xác để chọn dải cột, bỏ qua pitch)."""
    def col(y):
        bearing = math.atan2(y, target.forward_m) - yaw_rad
        return cx - fx * math.tan(bearing)
    return col(target.lateral_left_m), col(target.lateral_right_m)


def median_angle(values: Sequence[float]) -> float:
    return float(np.median(np.asarray(values, dtype=np.float64)))
