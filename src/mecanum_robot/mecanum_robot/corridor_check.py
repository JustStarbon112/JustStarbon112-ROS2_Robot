"""Chẩn đoán khe hẹp trên map cho Nav2 (ADR-025): khe nào planner/MPPI đi được với footprint + lề hiện tại.

Ý tưởng: khoảng cách từ mỗi ô trống tới vật cản gần nhất (distance transform). Trên đường tâm của vùng trống (khung xương), bề rộng
khe = 2 × khoảng cách. Robot mecanum đi được khi:
* planner Smac2D: tâm robot cách vật > bán kính inscribed (ô có cost < INSCRIBED);
* MPPI (footprint): nửa bề rộng thân + lề va chạm ≤ khoảng cách (đi dọc khe, có thể đi ngang nhờ bánh mecanum).
Ô "chưa biết" coi như vật cản (planner `allow_unknown: False`).
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .map_cleanup import FREE, SLAM_FREE_THRESH, classes_from_gray, wall_segments  # noqa: F401  (tái dùng)


@dataclass
class RobotClearance:
    inscribed_m: float          # nửa cạnh ngắn của footprint
    half_width_m: float         # nửa bề rộng thân khi đi dọc khe (cạnh ngắn)
    margin_m: float             # MPPI collision_margin_distance

    @property
    def mppi_need_m(self) -> float:
        return self.half_width_m + self.margin_m


def footprint_clearance(footprint, margin_m: float) -> RobotClearance:
    pts = np.asarray(footprint, dtype=float)
    half_x, half_y = np.abs(pts[:, 0]).max(), np.abs(pts[:, 1]).max()
    short = min(half_x, half_y)
    return RobotClearance(inscribed_m=float(short), half_width_m=float(short), margin_m=float(margin_m))


def clearance_map(classes: np.ndarray, resolution: float) -> np.ndarray:
    """Khoảng cách (m) từ mỗi ô trống tới ô không-trống gần nhất (vật cản hoặc chưa biết)."""
    free = (classes == FREE).astype(np.uint8)
    return cv2.distanceTransform(free, cv2.DIST_L2, 5) * resolution


def bottlenecks(classes: np.ndarray, resolution: float, max_width_m: float = 0.9, min_sep_m: float = 0.3):
    """Các điểm hẹp nhất trên đường tâm vùng trống có bề rộng < ``max_width_m``.

    Trả list (hàng, cột, bề_rộng_m), mỗi khe một điểm (cực tiểu cục bộ, cách nhau ≥ ``min_sep_m``).
    """
    from .map_cleanup import _thin

    dist = clearance_map(classes, resolution)
    skeleton = (_thin(classes == FREE) > 0) & (dist > 0)
    width = 2.0 * dist
    candidates = skeleton & (width < max_width_m)
    # cực tiểu cục bộ theo đường tâm: không lớn hơn hàng xóm trong cửa sổ min_sep
    k = max(3, int(round(min_sep_m / resolution)) | 1)
    masked = np.where(skeleton, width, np.inf).astype(np.float32)
    local_min = cv2.erode(masked, np.ones((k, k), np.uint8))
    picks = np.argwhere(candidates & (masked <= local_min + 1e-6))
    out, taken = [], []
    for r, c in sorted(picks.tolist(), key=lambda rc: width[rc[0], rc[1]]):
        if any((r - tr) ** 2 + (c - tc) ** 2 < (min_sep_m / resolution) ** 2 for tr, tc in taken):
            continue
        taken.append((r, c))
        out.append((int(r), int(c), float(width[r, c])))
    return out


def verdict(width_m: float, robot: RobotClearance) -> tuple[bool, bool]:
    """(planner đi được, MPPI đi được) cho một khe bề rộng ``width_m``."""
    half = width_m / 2.0
    return half > robot.inscribed_m, half >= robot.mppi_need_m


def render(classes: np.ndarray, resolution: float, found, robots: dict, scale: int = 3) -> np.ndarray:
    """Ảnh BGR: nền map, mỗi khe một vòng tròn xanh (cả hai cấu hình qua) / cam (chỉ cấu hình mới qua) / đỏ (không qua)."""
    base = np.where(classes == FREE, 235, np.where(classes == 2, 30, 150)).astype(np.uint8)
    # Lớp ô theo hướng ảnh PGM (hàng 0 = phía trên map) ⇒ vẽ thẳng, không lật.
    img = cv2.cvtColor(cv2.resize(base, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST),
                       cv2.COLOR_GRAY2BGR)
    names = list(robots)
    for r, c, w in found:
        ok = [all(verdict(w, robots[n])) for n in names]
        color = (40, 170, 40) if all(ok) else ((0, 140, 255) if ok[-1] else (40, 40, 220))
        center = (int(c * scale + scale / 2), int(r * scale + scale / 2))
        cv2.circle(img, center, 3 * scale, color, 2)
        cv2.putText(img, f"{w * 100:.0f}", (center[0] + 4 * scale, center[1]), cv2.FONT_HERSHEY_SIMPLEX,
                    0.35 + 0.05 * scale, color, 1, cv2.LINE_AA)
    return img
