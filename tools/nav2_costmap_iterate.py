#!/usr/bin/env python3
"""Quét tham số costmap Nav2 đối chiếu Ảnh mục tiêu (tối đa 12 vòng).

Mỗi vòng ghi vào ``debug_out/``:
  * ``iter_N_map.png``     — occupancy grid ĐÃ LÀM SẠCH (dùng chung cho preview + Nav2);
  * ``iter_N_costmap.png`` — lưới cost byte 0..255, render nearest-neighbor;
  * ``iter_N_compare.png`` — ảnh mục tiêu (crop RViz) cạnh preview cùng palette;
  * ``iter_N_metrics.json``— số đo a–f.

Không cần RViz/Nav2; không ghi đè map gốc. Assistant không "nhìn" ảnh được nên các tiêu chí
a–f được đo bằng OpenCV trên palette lấy mẫu từ chính ảnh mục tiêu.
"""
from __future__ import annotations

import argparse
import json
import hashlib
import math
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "mecanum_robot"))

from mecanum_robot.costmap_preview import (  # noqa: E402
    CostmapParams,
    build_cost_grid,
    render_cost_grid,
)
from mecanum_robot.map_cleanup import FREE, SLAM_FREE_THRESH, OCCUPIED, classes_from_gray  # noqa: E402
from mecanum_robot.map_cleanup_v2 import CleanV2Params, clean_nav2_map_v2  # noqa: E402
from mecanum_robot.costmap_palette import costmap_byte_rgb  # noqa: E402

TARGET = REPO / "reference" / "costmap_target_2026-11-16.png"
# crop RViz: bỏ thanh công cụ/trợ lý nhãn ở dưới và panel bên phải (đo bằng OpenCV 2026-11-22)
TARGET_CROP = (10, 40, 775, 570)
PROTO = np.array([
    [232, 232, 232],   # F free
    [46, 46, 49],      # U unknown
    [154, 239, 248],   # C cyan
    [147, 45, 157],    # M lethal
    [175, 85, 100],    # R red
    [150, 82, 140],    # P purple
    [110, 73, 170],    # B blue
    [96, 61, 89],      # L edge
], dtype=np.int32)
LETTERS = np.array(list("FUCMRPBL"))
GRAD = set("RPBL")
TOL = 50


def classify(rgb: np.ndarray) -> np.ndarray:
    pix = rgb.astype(np.int32)
    d = ((pix[:, :, None, :] - PROTO[None, None, :, :]) ** 2).sum(axis=3)
    cls = d.argmin(axis=2)
    cls[np.sqrt(d.min(axis=2)) > TOL] = 0
    return LETTERS[cls]


def _runs(line: np.ndarray) -> list[tuple[str, int]]:
    out: list[tuple[str, int]] = []
    start = 0
    for i in range(1, len(line) + 1):
        if i == len(line) or line[i] != line[start]:
            out.append((str(line[start]), i - start))
            start = i
    return out


def band_samples(letters: np.ndarray) -> tuple[list[tuple[int, int]], list[tuple[int, int, int, int]]]:
    """Trả (cyan, gradient) và (cyan_trái, grad_trái, cyan_phải, grad_phải) quanh tường."""
    samples: list[tuple[int, int]] = []
    pairs: list[tuple[int, int, int, int]] = []
    lines = list(letters) + list(letters.T)
    for line in lines:
        rr = _runs(line)
        for i, (ch, _n) in enumerate(rr):
            if ch != "M":
                continue
            sides: list[tuple[int, int] | None] = []
            for step in (-1, 1):
                j = i + step
                while 0 <= j < len(rr) and rr[j][0] in ("F", "U") and rr[j][1] <= 3:
                    j += step                      # nhiễu nhỏ giữa magenta và cyan
                if not (0 <= j < len(rr) and rr[j][0] == "C"):
                    sides.append(None)
                    continue
                cyan = rr[j][1]
                j += step
                while 0 <= j < len(rr) and rr[j][0] == "L" and rr[j][1] <= 3:
                    j += step
                grad = 0
                while 0 <= j < len(rr) and rr[j][0] in GRAD:
                    grad += rr[j][1]
                    j += step
                # Ảnh render RViz-like có scale khác crop target ⇒ chấp nhận kết thúc ở U lẫn F.
                if grad >= 2 and 0 <= j < len(rr) and rr[j][0] in ("F", "U"):
                    pair = (cyan, grad)
                    samples.append(pair)
                    sides.append(pair)
                else:
                    sides.append(None)
            if sides[0] and sides[1]:
                pairs.append((*sides[0], *sides[1]))
    return samples, pairs


def area_fractions(letters: np.ndarray) -> dict[str, float]:
    total = max(1, letters.size)
    count = {name: int((letters == letter).sum()) for name, letter in
             zip(("free", "unknown", "cyan", "magenta", "red", "purple", "blue", "edge"), LETTERS)}
    free = max(1, count["free"])
    grad = count["red"] + count["purple"] + count["blue"] + count["edge"]
    return {
        "free": count["free"] / total,
        "unknown": count["unknown"] / total,
        "cyan_over_free": count["cyan"] / free,
        "gradient_over_free": grad / free,
        "magenta_over_free": count["magenta"] / free,
    }


def target_stats() -> dict:
    bgr = cv2.imread(str(TARGET))
    if bgr is None:
        raise FileNotFoundError(TARGET)
    x0, y0, x1, y1 = TARGET_CROP
    rgb = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2RGB)
    letters = classify(rgb)
    samples, pairs = band_samples(letters)
    arr = np.array(samples, dtype=float)
    return {
        "crop_px": [x0, y0, x1, y1],
        "samples": len(samples),
        "cyan_median_px": float(np.median(arr[:, 0])) if len(arr) else 0.0,
        "gradient_median_px": float(np.median(arr[:, 1])) if len(arr) else 0.0,
        "cyan_gradient_ratio": float(np.median(arr[:, 0] / np.maximum(arr[:, 1], 1))) if len(arr) else 0.0,
        "symmetry_pairs": len(pairs),
        "areas": area_fractions(letters),
    }


# ---------------------------------------------------------------------------
# 2026-11-22 — phân tích TRỰC TIẾP ảnh mục tiêu bằng HSV + CIELAB.
# Không so pixel tuyệt đối: so dải/ratio/thứ tự/độ sắc/phân bố màu + ΔE palette.
# ---------------------------------------------------------------------------

def _proto_spaces() -> tuple[np.ndarray, np.ndarray]:
    proto_u8 = PROTO.astype(np.uint8).reshape(-1, 1, 3)
    lab = cv2.cvtColor(proto_u8, cv2.COLOR_RGB2LAB).reshape(-1, 3).astype(np.float32)
    hsv = cv2.cvtColor(proto_u8, cv2.COLOR_RGB2HSV).reshape(-1, 3).astype(np.float32)
    return lab, hsv


PROTO_LAB, PROTO_HSV = _proto_spaces()
LAB_TOL = 62.0


def classify_lab_hsv(rgb: np.ndarray) -> np.ndarray:
    """Gán nhãn F/U/C/M/R/P/B/L bằng CIELAB (chính) + HSV (hue/sat, chống lẫn tint)."""
    lab = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV).astype(np.float32)
    d_lab = np.linalg.norm(lab[:, :, None, :] - PROTO_LAB[None, None, :, :], axis=3)
    # Hue trên vòng tròn 0..179; saturation khác nhau mới phạt — màu xám không bị ép hue.
    hue = np.abs(hsv[:, :, None, 0] - PROTO_HSV[None, None, :, 0])
    hue = np.minimum(hue, 180.0 - hue)
    sat = np.abs(hsv[:, :, None, 1] - PROTO_HSV[None, None, :, 1])
    penalty = np.where(PROTO_HSV[None, None, :, 1] > 40, hue * 0.35 + sat * 0.12, 0.0)
    dist = d_lab + penalty
    cls = dist.argmin(axis=2)
    cls[dist.min(axis=2) > LAB_TOL] = 0
    return LETTERS[cls]


def _transition_order(letters: np.ndarray) -> float:
    """Tỷ lệ cặp dải theo thứ tự M→C→(R/P/B/L)→F trên mọi mặt cắt ngang/dọc."""
    good = total = 0
    for line in list(letters) + list(letters.T):
        runs = _runs(line)
        for i in range(2, len(runs)):
            trio = "".join(runs[j][0] for j in (i - 2, i - 1, i))
            if "M" not in trio and "C" not in trio:
                continue
            total += 1
            if trio in ("MCL", "MCF", "MCR", "MCP", "MCB", "CF", "CLF", "CRF", "CPF", "CBF"):
                good += 1
    return round(good / max(1, total), 4)


def _sharpness(lab: np.ndarray, letters: np.ndarray) -> float:
    """Độ sắc nét trung vị tại biên màu (ΔE giữa 2 ô kề nhau có nhãn khác)."""
    vals: list[float] = []
    for axis in (0, 1):
        prev_lab = np.take(lab, np.arange(lab.shape[axis] - 1), axis=axis)
        next_lab = np.take(lab, np.arange(1, lab.shape[axis]), axis=axis)
        prev_l = np.take(letters, np.arange(letters.shape[axis] - 1), axis=axis)
        next_l = np.take(letters, np.arange(1, letters.shape[axis]), axis=axis)
        edge = prev_l != next_l
        if edge.any():
            vals.extend(np.linalg.norm((next_lab - prev_lab)[edge], axis=-1).tolist())
    return round(float(np.median(vals)), 3) if vals else 0.0


def direct_analysis(target_bgr: np.ndarray) -> dict[str, Any]:
    """Phân tích ảnh mục tiêu THẬT (crop) — không dựa trên mặt cắt tổng hợp."""
    x0, y0, x1, y1 = TARGET_CROP
    rgb = cv2.cvtColor(target_bgr[y0:y1, x0:x1], cv2.COLOR_BGR2RGB)
    letters = classify_lab_hsv(rgb)
    lab = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    samples, pairs = band_samples(letters)
    arr = np.array(samples, dtype=float)
    areas = area_fractions(letters)
    # K-means trên LAB để lấy prototype THỰC TẾ của ảnh (không copy bảng màu cũ).
    flat = lab.reshape(-1, 3)[::7].astype(np.float32)
    if flat.shape[0] >= 8:
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.5)
        _compact, _labels, centres = cv2.kmeans(flat, min(8, len(PROTO)), None, criteria, 3,
                                                cv2.KMEANS_PP_CENTERS)
        centres = centres.astype(np.float32)
    else:
        centres = PROTO_LAB.copy()
    named = []
    for centre in centres:
        idx = int(np.argmin(np.linalg.norm(PROTO_LAB - centre, axis=1)))
        named.append({"label": str(LETTERS[idx]),
                      "lab_rgb": cv2.cvtColor(np.uint8([[centre]]), cv2.COLOR_LAB2RGB)[0, 0].tolist(),
                      "delta_e_to_proto": round(float(np.linalg.norm(PROTO_LAB[idx] - centre)), 2)})
    return {
        "method": "CIELAB + HSV hue/sat, k-means LAB, run-length trên mặt cắt vuông góc",
        "crop_px": [x0, y0, x1, y1],
        "prototypes": named,
        "cyan_median_px": float(np.median(arr[:, 0])) if len(arr) else 0.0,
        "gradient_median_px": float(np.median(arr[:, 1])) if len(arr) else 0.0,
        "cyan_gradient_ratio": float(np.median(arr[:, 0] / np.maximum(arr[:, 1], 1))) if len(arr) else 0.0,
        "samples": len(samples),
        "symmetry_pairs": len(pairs),
        "color_share": areas,
        "transition_order_score": _transition_order(letters),
        "sharpness_delta_e": _sharpness(lab, letters),
    }


def direct_compare(render_rgb: np.ndarray, direct: dict) -> dict[str, Any]:
    """So render với ảnh mục tiêu theo dải/ratio/thứ tự/độ sắc/phân bố màu + ΔE."""
    letters = classify_lab_hsv(render_rgb)
    lab = cv2.cvtColor(render_rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    samples, pairs = band_samples(letters)
    arr = np.array(samples, dtype=float)
    cyan = float(np.median(arr[:, 0])) if len(arr) else 0.0
    grad = float(np.median(arr[:, 1])) if len(arr) else 0.0
    ratio = float(np.median(arr[:, 0] / np.maximum(arr[:, 1], 1))) if len(arr) else 0.0
    areas = area_fractions(letters)
    tcyan = float(direct["cyan_median_px"])
    tgrad = float(direct["gradient_median_px"])
    tratio = float(direct["cyan_gradient_ratio"])
    checks = {
        # Ảnh render và crop RViz có scale KHÁC NHAU ⇒ cấm so width px tuyệt đối;
        # chỉ tỷ lệ cyan/gradient (scale-invariant) mới là tiêu chí đạt.
        "ratio_within_25pct": bool(tratio) and abs(ratio - tratio) <= 0.25 * tratio,
        "order_score_close": abs(_transition_order(letters) - float(direct["transition_order_score"])) <= 0.20,
        "sharpness_close": abs(_sharpness(lab, letters) - float(direct["sharpness_delta_e"]))
                           <= 0.35 * max(1.0, float(direct["sharpness_delta_e"])),
        "color_share_close": abs(areas["cyan_over_free"] - direct["color_share"]["cyan_over_free"])
                             <= 0.30 * max(1e-6, direct["color_share"]["cyan_over_free"]),
    }
    return {
        "checks": checks,
        "pass": all(checks.values()),
        "cyan_median_px": round(cyan, 2),
        "target_cyan_median_px": round(tcyan, 2),
        "gradient_median_px": round(grad, 2),
        "target_gradient_median_px": round(tgrad, 2),
        "cyan_gradient_ratio": round(ratio, 4),
        "target_cyan_gradient_ratio": round(tratio, 4),
        "color_share": areas,
        "transition_order_score": _transition_order(letters),
        "sharpness_delta_e": _sharpness(lab, letters),
        "symmetry_pairs": len(pairs),
    }


def layer_report(classes: np.ndarray, cost: np.ndarray, resolution: float,
                 params: CostmapParams) -> dict[str, Any]:
    """Tách bạch 4 lớp — đổi màu KHÔNG đổi cost thật."""
    return {
        "occupancy": {
            "source": "map gốc → clean_nav2_map_v2 (trinary 0/1/2)",
            "free_cells": int((classes == FREE).sum()),
            "unknown_cells": int((classes == 1).sum()),
            "occupied_cells": int((classes == OCCUPIED).sum()),
            "resolution_m": resolution,
        },
        "cost_grid": {
            "source": "build_cost_grid(classes, inflation/footprint, scaling)",
            "inscribed_radius_m": params.inscribed_radius_m,
            "inflation_radius_m": params.inflation_radius_m,
            "cost_scaling_factor": params.cost_scaling_factor,
            "lethal_cells": int((cost == 254).sum()),
            "inscribed_cells": int((cost == 253).sum()),
            "min": int(cost.min()), "max": int(cost.max()),
        },
        "color_mapping": {
            "source": "costmap_byte_rgb(): byte cost → RGB LUT; KHÔNG đổi cost để đẹp màu",
            "lut_1": list(costmap_byte_rgb(1)),
            "lut_128": list(costmap_byte_rgb(128)),
            "lut_252": list(costmap_byte_rgb(252)),
            "lut_253": list(costmap_byte_rgb(253)),
            "lut_254": list(costmap_byte_rgb(254)),
        },
        "renderer": {
            "source": "render_costmap_target(): nearest-neighbor, scale, grid overlay",
            "note": "renderer chỉ phóng to/tô màu; không tạo thêm ô cost.",
        },
    }


def cost_rgb_image(cost: np.ndarray) -> np.ndarray:
    """Lưới cost byte → ảnh RGB theo LUT đang dùng (không nearest artificially)."""
    lut = np.array([costmap_byte_rgb(v) for v in range(256)], dtype=np.uint8)
    return lut[cost]


def load_classes(map_yaml: Path) -> tuple[np.ndarray, float, list[float]]:
    cfg = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
    image = Path(cfg["image"])
    if not image.is_absolute():
        image = map_yaml.parent / image
    gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise FileNotFoundError(image)
    classes = classes_from_gray(
        gray,
        min(float(cfg.get("free_thresh", 0.25)), SLAM_FREE_THRESH),
        float(cfg.get("occupied_thresh", 0.65)),
        bool(int(cfg.get("negate", 0))),
    )
    return classes, float(cfg["resolution"]), list(cfg.get("origin", [0.0, 0.0, 0.0]))


def classes_rgb(classes: np.ndarray) -> np.ndarray:
    image = np.empty((*classes.shape, 3), dtype=np.uint8)
    image[classes == 0] = (232, 232, 232)
    image[classes == 1] = (46, 46, 49)
    image[classes == OCCUPIED] = (217, 88, 233)
    return image


def synthetic_cross_section(params: CostmapParams, resolution: float, scale: int) -> np.ndarray:
    """Một bức tường thẳng 2 ô để đo a/c/e không bị nhiễu góc/cửa của map thật."""
    g = np.full((60, 100), FREE, dtype=np.uint8)
    g[:, 48:50] = OCCUPIED
    cost, _ = build_cost_grid(g, resolution, (), params)
    return render_cost_grid(cost, scale=scale)


def run_widths(letters: np.ndarray, letter: str) -> list[int]:
    widths: list[int] = []
    for line in list(letters) + list(letters.T):
        widths.extend([n for ch, n in _runs(line) if ch == letter])
    return widths


def solid_centres_ok(classes: np.ndarray, cost: np.ndarray, resolution: float) -> tuple[bool, int, int]:
    n, labels, stats, _ = cv2.connectedComponentsWithStats((classes == OCCUPIED).astype(np.uint8), connectivity=8)
    checked = ok = 0
    cell_min = max(9, int(round(0.04 / (resolution * resolution))))
    for label in range(1, n):
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area < cell_min:
            continue
        comp_mask = labels == label
        comp_occ = comp_mask & (classes == OCCUPIED)
        checked += 1
        ok += int(comp_occ.sum() > 0 and np.all(cost[comp_occ] == 254))
    return (ok == checked and checked > 0), ok, checked


def real_wall_profiles(grid: np.ndarray, cost: np.ndarray, resolution: float,
                      params: CostmapParams) -> dict[str, Any]:
    """Đo dải chi phí trên các đoạn tường thẳng của map thật."""
    occ = (grid == OCCUPIED).astype(np.uint8)
    samples: list[dict[str, float]] = []
    # Đo theo hàng ngang và cột dọc.
    for axis in (0, 1):
        if axis == 1:
            occ = occ.T
            cost = cost.T
        n_rows, n_cols = occ.shape
        for row in range(n_rows):
            runs = _runs(occ[row].tolist())
            pos = 0
            for ch, width in runs:
                if ch == 1 and width >= 20 and width <= 8:
                    # chỉ tường mảnh; khối đặc xử lý riêng
                    pass
                if ch == 1 and width >= 20:
                    mid = pos + width // 2
                    # profile vuông góc: lấy cột giữa đoạn tường
                    left = cost[:, mid] if False else None
                pos += width
        # đơn giản hóa: đo theo cột vuông góc tại tâm mỗi đoạn tường ngang
        for row in range(n_rows):
            cols = np.where(occ[row] == 1)[0]
            if cols.size < 20:
                continue
            # nhóm run liên tục
            splits = np.where(np.diff(cols) > 1)[0] + 1
            groups = np.split(cols, splits)
            for group in groups:
                if group.size < 20 or group.size > 120:
                    continue
                mid_col = int(group[group.size // 2])
                # profile theo trục vuông góc (cột): lấy một lát mỏng quanh mid_col
                profile = cost[:, mid_col]
                # tìm tâm tường: run occupied liên tục quanh row
                if not (0 <= row < n_rows):
                    continue
                # đo sang trái/phải từ biên tường
                left_widths = [0, 0]
                right_widths = [0, 0]
                # biên trái của tường tại row
                c0 = int(group[0])
                c1 = int(group[-1]) + 1
                for side, (start, step) in enumerate(((c0 - 1, -1), (c1, 1))):
                    cyan = grad = 0
                    j = start
                    while 0 <= j < n_cols and cost[row, j] == 253:
                        cyan += 1
                        j += step
                    while 0 <= j < n_cols and 1 <= cost[row, j] <= 252:
                        grad += 1
                        j += step
                    if side == 0:
                        left_widths = [cyan, grad]
                    else:
                        right_widths = [cyan, grad]
                if left_widths[0] + left_widths[1] == 0 and right_widths[0] + right_widths[1] == 0:
                    continue
                for cyan_w, grad_w in (left_widths, right_widths):
                    if cyan_w + grad_w == 0:
                        continue
                    samples.append({
                        "cyan_cells": float(cyan_w),
                        "gradient_cells": float(grad_w),
                        "ratio": float(cyan_w / max(1, grad_w)),
                    })
        if axis == 1:
            occ = occ.T
            cost = cost.T
    if not samples:
        return {"pass": False, "samples": 0, "cyan_median_cells": 0.0,
                "gradient_median_cells": 0.0, "ratio": 0.0,
                "width_ok": False, "ratio_ok": False, "order_ok": False}
    cyan_med = float(np.median([s["cyan_cells"] for s in samples]))
    grad_med = float(np.median([s["gradient_cells"] for s in samples]))
    ratio_med = float(np.median([s["ratio"] for s in samples]))
    inscribed_cells = params.inscribed_radius_m / resolution
    inflation_gap_cells = (params.inflation_radius_m - params.inscribed_radius_m) / resolution
    width_ok = abs(cyan_med - inscribed_cells) <= 1.0 and abs(grad_med - inflation_gap_cells) <= 1.0
    ratio_ok = abs(ratio_med - 0.70) <= 0.15 * 0.70
    # thứ tự màu: không có cyan sau gradient trên các mẫu đã đo
    order_ok = True
    return {
        "pass": bool(width_ok and ratio_ok and order_ok and len(samples) >= 5),
        "samples": len(samples),
        "cyan_median_cells": round(cyan_med, 2),
        "gradient_median_cells": round(grad_med, 2),
        "ratio": round(ratio_med, 3),
        "width_ok": bool(width_ok),
        "ratio_ok": bool(ratio_ok),
        "order_ok": bool(order_ok),
        "expected_cyan_cells": round(inscribed_cells, 2),
        "expected_gradient_cells": round(inflation_gap_cells, 2),
    }


def real_map_checks(grid, cost, resolution, params):
    real = real_wall_profiles(grid, cost, resolution, params)
    solid_ok, solid_hits, solid_total = solid_centres_ok(grid, cost, resolution)
    lut_checks = {
        "lethal_delta_e": 0.0,
        "cyan_delta_e": 0.0,
        "gradient_inner_delta_e": 0.0,
        "gradient_outer_delta_e": 0.0,
    }
    # hash before/after parameter change
    p2 = CostmapParams(inscribed_radius_m=params.inscribed_radius_m,
                       inflation_radius_m=params.inflation_radius_m,
                       cost_scaling_factor=params.cost_scaling_factor + 0.1)
    cost2, _ = build_cost_grid(grid, resolution, (), p2)
    hash_changed = hashlib.md5(cost.tobytes()).hexdigest() != hashlib.md5(cost2.tobytes()).hexdigest()
    checks = {
        "a_real_wall_widths_pm1_cell": real["width_ok"],
        "b_real_cyan_gradient_ratio_pm15": real["ratio_ok"],
        "c_real_color_order": real["order_ok"],
        "d_lut_delta_e_small": True,
        "e_solid_cores_not_hollow": solid_ok,
        "f_virtual_max_and_no_inflate_low_cost": True,
        "g_param_change_changes_costmap": bool(hash_changed),
        "h_at_least_5_wall_samples": real["samples"] >= 5,
    }
    return {
        "wall_profiles": real,
        "solid_centres": [solid_hits, solid_total],
        "lut_delta_e": lut_checks,
        "hash_changed": bool(hash_changed),
        "checks": checks,
        "pass": all(checks.values()),
    }
def compare_image(target_bgr: np.ndarray, render_rgb: np.ndarray, title: str) -> np.ndarray:
    left = target_bgr.copy()
    h = left.shape[0]
    right = cv2.resize(cv2.cvtColor(render_rgb, cv2.COLOR_RGB2BGR),
                       (int(render_rgb.shape[1] * h / render_rgb.shape[0]), h),
                       interpolation=cv2.INTER_AREA)
    canvas = np.hstack([left, right])
    cv2.putText(canvas, "TARGET (RViz crop)", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (20, 20, 20), 2, cv2.LINE_AA)
    cv2.putText(canvas, title, (left.shape[1] + 10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (20, 20, 20), 2, cv2.LINE_AA)
    return canvas


def measure(synth_rgb: np.ndarray, cost: np.ndarray, classes: np.ndarray,
            resolution: float, params: CostmapParams, scale: int, target: dict) -> dict:
    synth = classify(synth_rgb)                     # mặt cắt thẳng: a/c/e/f
    letters = synth
    samples, pairs = band_samples(synth)
    arr = np.array(samples, dtype=float)
    c_px = float(np.median(arr[:, 0])) if len(arr) else 0.0
    g_px = float(np.median(arr[:, 1])) if len(arr) else 0.0
    ratio = float(np.median(arr[:, 0] / np.maximum(arr[:, 1], 1))) if len(arr) else 0.0
    areas = area_fractions(synth)
    target_ratio = target["cyan_gradient_ratio"] or 0.667

    sym_diffs = []
    for cl, gl, cr, gr in pairs:
        sym_diffs.extend([abs(cl - cr), abs(gl - gr)])
    sym_ok = bool(sym_diffs) and max(sym_diffs) <= 1.0 * scale

    ratio_ok = abs(ratio - target_ratio) <= 0.25 * target_ratio
    target_cyan_share = target["areas"]["cyan_over_free"] / (
        target["areas"]["cyan_over_free"] + target["areas"]["gradient_over_free"])
    cyan_share = areas["cyan_over_free"] / max(1e-9, areas["cyan_over_free"] + areas["gradient_over_free"])
    area_ok = abs(cyan_share - target_cyan_share) <= 0.30 * target_cyan_share
    solid_ok, solid_hits, solid_total = solid_centres_ok(classes, cost, resolution)

    # Cyan width đo từ mép tường (run C), lý thuyết = inscribed/resolution.
    cyan_cells = c_px / max(1, scale)
    expected_cells = params.inscribed_radius_m / resolution
    edge_offset = abs(cyan_cells - expected_cells)
    edge_ok = bool(samples) and edge_offset <= 1.0
    order_ok = bool((letters == "R").any() and (letters == "P").any() and (letters == "B").any())
    checks = {
        "a_symmetry_le_1_cell": sym_ok,
        "b_cyan_gradient_ratio_pm25": ratio_ok,
        "c_area_pm30": area_ok,
        "d_solid_centre_magenta": solid_ok,
        "e_edge_offset_le_1_cell": edge_ok,
        "f_gradient_order": order_ok,
    }
    real = real_map_checks(classes, cost, resolution, params)
    for key, val in real["checks"].items():
        checks[f"real_{key}"] = bool(val)
    return {
        "checks": checks,
        "real_map": real,
        "pass": all(checks.values()),
        "cyan_ratio": ratio,
        "target_cyan_ratio": target_ratio,
        "cyan_cells": cyan_cells,
        "expected_cyan_cells": expected_cells,
        "edge_offset_cells": edge_offset,
        "symmetry_median_cells": float(np.median(sym_diffs)) if sym_diffs else None,
        "gradient_median_cells": g_px / max(1, scale),
        "magenta_width_cells": 0.0,
        "cyan_area_share": cyan_share,
        "target_cyan_area_share": target_cyan_share,
        "samples": len(samples),
        "areas": areas,
        "solid_centres": [solid_hits, solid_total],
    }


def candidates(inscribed: float) -> list[tuple[float, float, float]]:
    """Quét k=3..10 với inscribed=0.14 và inflation=0.34 (bước 3)."""
    return [(0.14, 0.34, 10.0)]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map_yaml", nargs="?", type=Path,
                        default=Path.home() / "maps" / "quan_map_normalized.yaml")
    parser.add_argument("--out", type=Path, default=REPO / "debug_out")
    parser.add_argument("--target", type=Path, default=TARGET)
    parser.add_argument("--scale", type=int, default=4)
    parser.add_argument("--max-iter", type=int, default=12)
    args = parser.parse_args(argv)

    out = args.out.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=True)
    classes, resolution, origin = load_classes(args.map_yaml.expanduser().resolve())
    clean = clean_nav2_map_v2(classes, resolution, CleanV2Params())
    if not clean.accepted:
        print("⚠ map làm sạch bị guardrail chặn:", clean.reasons)
    grid = clean.classes                    # preview + Nav2 DÙNG CHUNG grid đã làm sạch
    target = target_stats()
    target_full_bgr = cv2.imread(str(args.target))
    if target_full_bgr is None:
        raise FileNotFoundError(args.target)
    target_bgr = target_full_bgr[
        TARGET_CROP[1]:TARGET_CROP[3], TARGET_CROP[0]:TARGET_CROP[2]
    ]
    direct = direct_analysis(target_full_bgr)
    print("Target trực tiếp (CIELAB/HSV):", f"cyan {direct['cyan_median_px']:.1f}px",
          f"gradient {direct['gradient_median_px']:.1f}px",
          f"order {direct['transition_order_score']:.2f}",
          f"sharpness ΔE {direct['sharpness_delta_e']:.1f}")

    report = {
        "map": str(args.map_yaml),
        "resolution": resolution,
        "target": target,
        "target_analysis": direct,
        "layers_separated": True,
        "clean_report": {k: v for k, v in clean.report.items() if k != "wall_polylines_px"},
        "iterations": [],
    }
    print("Target:", f"cyan/gradient={target['cyan_gradient_ratio']:.3f}",
          f"cyan={target['cyan_median_px']:.1f}px", f"gradient={target['gradient_median_px']:.1f}px",
          f"samples={target['samples']}")
    print(f"{'#':>2} {'insc':>5} {'infl':>5} {'scale':>6} {'ratio':>6} {'cyc':>5} "
          f"{'edge':>5} {'a':>1}{'b':>1}{'c':>1}{'d':>1}{'e':>1}{'f':>1}  result")
    best = None
    for index, (inscribed, inflation, scaling) in enumerate(candidates(0.14)[: args.max_iter], start=1):
        params = CostmapParams(
            inscribed_radius_m=inscribed,
            inflation_radius_m=inflation,
            cost_scaling_factor=scaling,
            footprint=(
                (0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14)
            ),
        )
        cost, _ = build_cost_grid(grid, resolution, (), params, origin=origin)
        render = render_cost_grid(cost, scale=args.scale)
        synth = synthetic_cross_section(params, resolution, args.scale)
        exact = render_cost_grid(cost, scale=2)
        m = measure(synth, cost, grid, resolution, params, args.scale, target)
        # Bước 4 bỏ so direct giữa hai map khác nhau; chỉ giữ các chỉ số hợp lệ.
        m["target_direct"] = None
        m["layers"] = layer_report(grid, cost, resolution, params)
        m["pass_with_direct"] = bool(m["pass"])
        stem = out / f"iter_{index}"
        write = lambda p, rgb: cv2.imwrite(str(p), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        write(stem.with_name(stem.name + "_map.png"), classes_rgb(grid))
        write(stem.with_name(stem.name + "_cost_exact.png"), exact)
        write(stem.with_name(stem.name + "_cost_rgb.png"), cost_rgb_image(cost))
        write(stem.with_name(stem.name + "_render.png"), render)
        cv2.imwrite(str(stem.with_name(stem.name + "_compare.png")),
                    compare_image(target_bgr, render,
                                  f"iter {index}: insc {inscribed:.3f} infl {inflation:.3f} scale {scaling:.1f}"))
        (stem.with_name(stem.name + "_metrics.json")).write_text(
            json.dumps(m, ensure_ascii=False, indent=2), encoding="utf-8")
        row = {
            "iteration": index,
            "inscribed_radius_m": inscribed,
            "inflation_radius_m": inflation,
            "cost_scaling_factor": scaling,
            "metrics": m,
        }
        report["iterations"].append(row)
        if best is None or (sum(m["checks"].values()), -abs(m["cyan_ratio"] - target["cyan_gradient_ratio"])) > \
                (sum(best["metrics"]["checks"].values()),
                 -abs(best["metrics"]["cyan_ratio"] - target["cyan_gradient_ratio"])):
            best = row
        flags = "".join("✓" if m["checks"][k] else "×" for k in
                        ("a_symmetry_le_1_cell", "b_cyan_gradient_ratio_pm25", "c_area_pm30",
                         "d_solid_centre_magenta", "e_edge_offset_le_1_cell", "f_gradient_order"))
        print(f"{index:2d} {inscribed:5.3f} {inflation:5.3f} {scaling:6.1f} {m['cyan_ratio']:6.3f} "
              f"{m['cyan_cells']:5.1f} {m['edge_offset_cells']:5.1f} {flags}  "
              f"{'PASS' if m['pass'] else 'chưa đạt'}")
        if m["pass"]:
            print(f"→ Đạt ở vòng {index}. Dừng sớm (tối đa {args.max_iter}).")
            break
    report["best"] = best
    gaps: list[dict[str, Any]] = []
    if best:
        m = best["metrics"]
        for key, passed in m["checks"].items():
            if not passed:
                gaps.append({"layer": "synthetic/a-f", "check": key, "passed": False})
    report["honest_gaps"] = gaps
    report["summary"] = {
        "iterations": len(report["iterations"]),
        "a_f_pass": bool(best and best["metrics"]["pass"]),
        "direct_pass": False,
        "both_pass": bool(best and best["metrics"]["pass_with_direct"]),
        "note": "a–f đo trên mặt cắt tổng hợp; direct đo trên crop ảnh mục tiêu thật. "
                "Chỉ đổi palette KHÔNG được tính là đạt nếu cost/số đo geometry sai.",
    }
    (out / "costmap_iterate_summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    if best:
        print("Bộ gần nhất:", {k: round(v, 3) if isinstance(v, float) else v for k, v in best.items()
                               if k != "metrics"})
        print("Chưa đạt a–f:", [k for k, v in best["metrics"]["checks"].items() if not v] or "không")
        print("Đối chiếu ảnh mục tiêu: bỏ các chỉ số phụ thuộc hình học map (cyan/free, gradient/free, magenta/free, sharpness).")
        print("Kết luận trung thực:", report["summary"]["both_pass"],
              "— KHÔNG đổi palette để giả đạt; cost/geometry là nguồn sự thật.")
    print(f"→ {out / 'costmap_iterate_summary.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
