#!/usr/bin/env python3
"""ADR-137: đo độ khớp dải màu static costmap với ảnh tham chiếu arXiv "Natural-Language to Nav2".

Dựng một bức tường giả, tạo cost đúng công thức Nav2 InflationLayer với tham số thật (nav2_params.yaml), tô bằng:
  * palette SAS (byte cost → RGB, ``costmap_palette.sas_costmap_byte_rgb`` = ``pre_nav_palette.js``),
  * đường RViz (cost → OccupancyGrid 0..100 → ``render_costmap_lut_texture``),
rồi đo màu trung bình từng dải và so với mốc đo trên ảnh mẫu bằng ΔE (CIELAB, CIE76).

Chạy:  python3 scripts/costmap_palette_match.py [--reference ảnh_mẫu.png]
Thoát mã 1 nếu dải nào ΔE >= 3.
"""
from __future__ import annotations

import argparse
import math
import sys

import cv2
import numpy as np

# Mốc đo trên ảnh mẫu (mặt cắt qua tường, panel (a) Robot 1).
REFERENCE = {
    "tường (254)": (69, 9, 73),
    "inscribed (253)": (195, 251, 253),
    "inflation sát": (220, 182, 202),
    "inflation xa": (202, 181, 223),
    "trống (0)": (254, 254, 254),
}


def lab(rgb) -> np.ndarray:
    px = np.uint8([[list(rgb)]])
    return cv2.cvtColor(px, cv2.COLOR_RGB2LAB).astype(np.float64)[0, 0] * [100 / 255, 1, 1] - [0, 128, 128]


def delta_e(a, b) -> float:
    return float(np.linalg.norm(lab(a) - lab(b)))


def nav2_cost(dist_m: np.ndarray, radius: float, scaling: float, inscribed: float) -> np.ndarray:
    cost = np.zeros(dist_m.shape, np.int32)
    cost[dist_m <= 0.0] = 254
    ins = (dist_m > 0) & (dist_m <= inscribed)
    cost[ins] = 253
    band = (dist_m > inscribed) & (dist_m <= radius)
    cost[band] = np.floor(252.0 * np.exp(-scaling * (dist_m[band] - inscribed))).clip(1, 252)
    return cost


def cost_to_level(c: int) -> int:
    """Bảng dịch Nav2 cost → OccupancyGrid (costmap_2d_publisher)."""
    if c == 0:
        return 0
    if c == 253:
        return 99
    if c == 254:
        return 100
    if c == 255:
        return -1
    return 1 + int(97 * (c - 1) / 251)


def band_means(rgb_row: np.ndarray, dist_m: np.ndarray, radius: float, inscribed: float) -> dict:
    mid = inscribed + 0.43 * (radius - inscribed)
    masks = {
        "tường (254)": dist_m <= 0,
        "inscribed (253)": (dist_m > 0) & (dist_m <= inscribed),
        "inflation sát": (dist_m > inscribed) & (dist_m <= mid),
        "inflation xa": (dist_m > mid) & (dist_m <= radius),
        "trống (0)": dist_m > radius,
    }
    return {k: tuple(int(round(v)) for v in rgb_row[m].mean(0)) for k, m in masks.items() if m.any()}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--reference", help="ảnh mẫu (chỉ để in lại mặt cắt đo được, không bắt buộc)")
    args = ap.parse_args()
    from mecanum_robot.costmap_palette import sas_costmap_byte_rgb, sas_inflation_params, costmap_level_to_byte
    radius, scaling, inscribed = sas_inflation_params()
    res = 0.0025                                   # mặt cắt mịn 2.5 mm
    dist = np.arange(-0.03, radius + 0.08, res)
    dist = np.where(dist < 0, 0.0, dist)
    cost = nav2_cost(dist, radius, scaling, inscribed)
    sas = np.array([sas_costmap_byte_rgb(int(c)) for c in cost], np.float64)
    rviz = np.array([sas_costmap_byte_rgb(costmap_level_to_byte(cost_to_level(int(c)))) for c in cost], np.float64)
    print(f"Tham số Nav2: inflation_radius={radius} m, cost_scaling={scaling}, inscribed={inscribed} m")
    worst = 0.0
    for name, rgb in (("SAS", sas), ("RViz", rviz)):
        print(f"\n{name}:")
        for band, mean in band_means(rgb, dist, radius, inscribed).items():
            ref = REFERENCE[band]
            de = delta_e(mean, ref)
            worst = max(worst, de)
            print(f"  {band:<16} {str(mean):<18} mẫu {str(ref):<18} ΔE = {de:4.1f} {'✓' if de < 3 else '✗'}")
    print(f"\nΔE lớn nhất: {worst:.1f} (ngưỡng < 3 ⇒ mắt thường không phân biệt)")
    return 0 if worst < 3 else 1


if __name__ == "__main__":
    sys.exit(main())
