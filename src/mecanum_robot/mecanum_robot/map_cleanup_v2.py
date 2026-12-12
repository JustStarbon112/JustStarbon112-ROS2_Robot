"""Làm sạch occupancy map SLAM phiên bản 2 cho Nav2 — có cổng an toàn và idempotent.

Khác với ``nav2_ready_clean`` (giữ nguyên cho tương thích), module này:

* chạy trên **bản gốc** do người gọi truyền vào, không đọc/ghi file;
* tách vật cản nhỏ theo *diện tích + độ dày + khoảng cách cô lập* thay vì chỉ diện tích;
* phát hiện **tường đôi do drift loop-closure 10–30 cm** và KHÔNG gộp — chỉ cảnh báo;
* gộp tường đôi ≤10 cm, nắn tường, làm đều dày tối thiểu 5 cm nhưng **giữ nguyên vật cản đặc**;
* làm mịn biên bằng median có kiểm chứng;
* đo trước/sau bằng :mod:`map_quality` và **từ chối** nếu làm mất vùng trống/hành lang;
* **không lặp trên output**: mỗi lần gọi là một phép biến đổi tất định từ
  đúng mảng đầu vào; tool chỉnh bản đồ luôn truyền bản gốc nên bấm ⚡ nhiều lần cho
  kết quả bit-identical. Chạy lại trên chính output là hành vi không được hỗ
  trợ (giống mọi pipeline hình thái học) và sẽ bị guardrail chặn nếu mòn map.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np
from scipy.ndimage import binary_fill_holes

from .map_cleanup import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    CleanupParams,
    auto_clean,
    bridge_wall_gaps,
    clear_outside_walls,
    clear_outside_walls_preserve_regions,
    dominant_wall_angle,
    uniform_walls,
    wall_segments,
)
from .map_quality import (
    ThicknessParams,
    describe_thickness,
    diff_statistics,
    guardrail,
    measure_map,
    wall_thickness_stats,
)
from .wall_thickness import ThicknessReductionParams, reduce_wall_thickness


@dataclass
class CleanV2Params:
    """Tham số mặc định đã cân theo map nhà 4×4.5 m, 0.0125 m/px."""

    min_speck_m2: float = 0.02
    max_speck_thickness_m: float = 0.07
    speck_isolation_m: float = 0.10
    max_gap_m: float = 0.15
    merge_double_wall_m: float = 0.10
    drift_min_m: float = 0.10
    drift_max_m: float = 0.30
    drift_angle_tol_deg: float = 8.0
    drift_min_overlap: float = 0.30
    wall_thickness_m: float = 0.05
    solid_thickness_m: float = 0.25
    fill_unknown_m2: float = 0.5
    free_speck_m2: float = 0.5
    smooth_contours: bool = True
    # ADR-051: vector hoá tường ⇒ đoạn thẳng sắc, dày đều; bỏ vỏ ngoài (tường đôi drift) xa vùng đi được > trim_outer_m
    vectorize_walls: bool = True
    vector_method: str = "contour"   # "contour" (thẳng, 2–3 px) hoặc "skeleton" (giữ làm fallback)
    vector_epsilon_m: float = 0.03
    vector_snap_deg: float = 3.0
    vector_min_wall_m: float = 0.20
    vector_spur_m: float = 0.12
    vector_min_thickness_m: float = 0.0125
    vector_max_thickness_m: float = 0.0375
    vector_contour_dilate_px: int = 2
    vector_contour_dilate_m: float = 0.025
    trim_outer_m: float = 0.08
    max_free_change_pct: float = 8.0
    max_occupied_increase_pct: float = 15.0
    min_bottleneck_m: float | None = 0.30
    max_bottleneck_loss_m: float = 0.05
    max_iterations: int = 1  # giữ 1: lặp lại uniform_walls làm mòn tường
    # ADR-052: cổng lối đi theo robot (bán kính nội tiếp footprint); None ⇒ dùng "hành lang hẹp nhất" cũ
    robot_radius_m: float | None = 0.14
    # 2026-11-22: vật đặc — lấp lỗ nhỏ/đường mảnh TRONG KHỐI, không đụng phòng/hành lang;
    # gộp mảnh vụn nếu cách nhau < 2 × robot radius. Guardrail p20/p10 vẫn áp dụng.
    fill_object_holes: bool = True
    object_hole_max_m2: float = 0.04
    object_hole_max_fraction: float = 0.20
    remove_solid_thin_lines: bool = True
    merge_fragments: bool = True
    fragment_max_m2: float = 0.03
    fragment_gap_factor: float = 2.0
    fragment_bridge_cells: int = 2
    # 2026-11-22 — tham số mới cho yêu cầu "Làm sạch cho Nav2" (đều là UI-adjustable).
    # Mặc định suy từ map thật: tường 7.5 cm (6 ô @ 0.0125 m/px) ⇒ target 3 cm.
    target_wall_thickness_cm: float = 3.0
    max_wall_thickness_reduction_pct: float = 50.0
    min_noise_area_cm2: float = 200.0
    small_obstacle_filter: bool = True
    preserve_thin_walls: bool = True
    preserve_unknown: bool = True
    # Editor pipeline: keep every substantial free component instead of only
    # the largest one.  Default False preserves the historical v2 behaviour
    # for callers/tests that expect the older exterior trim.
    safe_exterior: bool = False
    exterior_min_free_m2: float = 0.10
    exterior_min_occupied_m2: float = 0.02
    preview_wall_thickness: bool = True
    preview_removed_components: bool = True

    def as_dict(self) -> dict[str, Any]:
        return {
            k: v
            for k, v in self.__dict__.items()
        }


@dataclass
class CleanResult:
    classes: np.ndarray
    report: dict[str, Any] = field(default_factory=dict)
    accepted: bool = True
    reasons: list[str] = field(default_factory=list)
    diff: dict[str, int] = field(default_factory=dict)


def _cells(meters: float, resolution: float) -> int:
    return max(1, int(round(meters / resolution)))


def _bresenham(a: tuple[int, int], b: tuple[int, int]) -> list[tuple[int, int]]:
    """Bresenham trên lưới ô (x=cột, y=hàng) — dùng để nối mảnh vụn, không blur."""
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    points: list[tuple[int, int]] = []
    while True:
        points.append((x0, y0))
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy
    return points


def _solid_core_mask(classes: np.ndarray, resolution: float, params: CleanV2Params) -> np.ndarray:
    """Lõi đặc của TỪNG component: chỉ lõi dày > solid_thickness_m mới được lấp lỗ."""
    occ = (classes == OCCUPIED).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    core = np.zeros_like(occ, dtype=bool)
    solid_px = params.solid_thickness_m / float(resolution)
    for label in range(1, n):
        mask = (labels == label).astype(np.uint8)
        if float(stats[label, cv2.CC_STAT_AREA]) < 9:      # quá nhỏ để có "lõi đặc"
            continue
        dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
        thick = 2.0 * float(dist.max())
        if thick <= solid_px:
            continue
        core |= 2.0 * dist >= solid_px
    return core


def _fill_solid_holes(
    classes: np.ndarray, resolution: float, params: CleanV2Params
) -> tuple[np.ndarray, dict[str, Any]]:
    """Lấp lỗ/khe hở NHỎ nằm hoàn toàn trong lõi đặc; phòng/hành lang lớn không bị lấp.

    ``binary_fill_holes`` chạy trên lõi đã tách theo component nên vùng trống bao quanh
    (phòng, hành lang) không bao giờ là "lỗ" của lõi. Thêm closing 3×3 (chỉ trong lõi)
    để xoá đường mảnh 1 ô chạy ngang khối đặc.
    """
    out = classes.copy()
    report = {"object_holes_filled": 0, "object_hole_cells": 0, "solid_thin_cells": 0}
    if not (params.fill_object_holes or params.remove_solid_thin_lines) or not classes.size:
        return out, report
    core = _solid_core_mask(classes, resolution, params)
    if not core.any():
        return out, report
    occ = (classes == OCCUPIED).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    cell_m2 = float(resolution) ** 2
    max_hole_px = params.object_hole_max_m2 / cell_m2
    k3 = np.ones((3, 3), np.uint8)
    keep_holes = np.zeros(occ.shape, dtype=bool)
    thin = np.zeros(occ.shape, dtype=bool)
    for label in range(1, n):
        comp = labels == label
        comp_core = comp & core
        if not comp_core.any():
            continue                                   # tường mảnh ⇒ KHÔNG phải vật đặc
        area_comp = int(stats[label, cv2.CC_STAT_AREA])
        # Component đủ dày ⇒ mọi lỗ nhỏ bên trong là lỗ của vật đặc, kể cả sát biên lỗ
        # (core distance transform bị co quanh lỗ nên không dùng làm "điểm chạm").
        core_dilated = comp

        if params.fill_object_holes:
            # ``binary_fill_holes`` trên CHÍNH component occupied: lỗ không bị phóng to bởi lõi đã co.
            holes = binary_fill_holes(comp) & ~comp
            holes &= (classes == FREE)
            hn, hl, hs, _ = cv2.connectedComponentsWithStats(holes.astype(np.uint8), connectivity=8)
            for hlabel in range(1, hn):
                hole = hl == hlabel
                hole_area = int(hs[hlabel, cv2.CC_STAT_AREA])
                if hole_area > max_hole_px:
                    continue                            # phòng/hành lang lớn ⇒ giữ nguyên
                if not (cv2.dilate(hole.astype(np.uint8), k3).astype(bool) & comp).any():
                    continue
                if hole_area / max(area_comp, 1) > params.object_hole_max_fraction:
                    continue
                keep_holes |= hole
                report["object_holes_filled"] += 1

    if params.remove_solid_thin_lines:
        # Khe 1 ô có thể CẮT ĐÔI component đặc ⇒ closing phải xét trên toàn occupied mask,
        # rồi giới hạn trong vùng lân cận lõi đặc để không hàn cả hành lang giữa hai vật.
        solid_px = max(2, int(round(params.solid_thickness_m / float(resolution))))
        near_core = cv2.dilate(core.astype(np.uint8),
                               np.ones((2 * solid_px + 1, 2 * solid_px + 1), np.uint8)).astype(bool)
        closed = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, k3).astype(bool)
        thin = closed & ~occ.astype(bool) & (classes == FREE) & near_core

    added = (keep_holes | thin) & (classes == FREE)
    out[added] = OCCUPIED
    report["object_hole_cells"] = int(keep_holes.sum())
    report["solid_thin_cells"] = int(thin.sum())
    return out, report


def _merge_fragments(
    classes: np.ndarray, resolution: float, params: CleanV2Params
) -> tuple[np.ndarray, dict[str, Any]]:
    """Gộp mảnh vụn nhỏ với vật cản gần nhất nếu khe hở < 2 × inscribed.

    Chỉ xét component nhỏ/mảnh (đã lọt ngưỡng ``fragment_max_m2``); tường song song
    dài (drift 10–30 cm) KHÔNG bị gộp. Guardrail ở `clean_nav2_map_v2` chặn nếu gộp
    làm hành lang hẹp đi > 0.05 m.
    """
    out = classes.copy()
    report = {"fragments_merged": 0, "fragment_cells_bridged": 0}
    if not params.merge_fragments:
        return out, report
    occ = (classes == OCCUPIED).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    if n <= 2:
        return out, report
    cell_m2 = float(resolution) ** 2
    max_area = params.fragment_max_m2 / cell_m2
    gap = _cells((params.robot_radius_m or 0.14) * params.fragment_gap_factor, resolution)
    bridge = int(params.fragment_bridge_cells)
    for label in range(1, n):
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area == 0 or area > max_area:
            continue
        mask = (labels == label).astype(np.uint8)
        dist = 2.0 * float(cv2.distanceTransform(mask, cv2.DIST_L2, 5).max())
        if dist > params.max_speck_thickness_m / float(resolution) + 1.0:
            continue
        others = (occ > 0) & ~mask
        if not others.any():
            continue
        dist_to_other = cv2.distanceTransform((1 - others).astype(np.uint8), cv2.DIST_L2, 5)
        dmax = float(dist_to_other[mask.astype(bool)].min())
        if dmax > gap + 1:
            continue
        y_idx, x_idx = np.nonzero(mask & (dist_to_other <= gap + 1))
        if len(x_idx) == 0:
            continue
        # điểm trên mảnh vụn gần vật khác nhất
        k = int(np.argmin(dist_to_other[y_idx, x_idx]))
        x0, y0 = int(x_idx[k]), int(y_idx[k])
        best = None
        for dy in range(-gap - 1, gap + 2):
            for dx in range(-gap - 1, gap + 2):
                x1, y1 = x0 + dx, y0 + dy
                if 0 <= y1 < out.shape[0] and 0 <= x1 < out.shape[1] and others[y1, x1]:
                    d = dx * dx + dy * dy
                    if best is None or d < best[0]:
                        best = (d, x1, y1)
        if best is None:
            continue
        _, x1, y1 = best
        line = _bresenham((x0, y0), (x1, y1))
        added = 0
        for x, y in line:
            for yy in range(max(0, y - bridge // 2), min(out.shape[0], y + bridge // 2 + 1)):
                for xx in range(max(0, x - bridge // 2), min(out.shape[1], x + bridge // 2 + 1)):
                    if out[yy, xx] == FREE:
                        out[yy, xx] = OCCUPIED
                        added += 1
        report["fragments_merged"] += 1
        report["fragment_cells_bridged"] += added
        occ = (out == OCCUPIED).astype(np.uint8)
    return out, report


def preview_noise_components(
    classes: np.ndarray, resolution: float, params: CleanV2Params | None = None
) -> dict[str, Any]:
    """CC + diện tích m²/độ dày → danh sách PHÂN LOẠI để preview, KHÔNG sửa map.

    Phân biệt: ``long_wall`` (giữ topology), ``near_wall`` (sát tường), ``solid``
    (khối đặc), ``small_obstacle``/``obstacle`` (nhiễu hay vật thật tuỳ diện tích).
    """
    p = copy.deepcopy(params or CleanV2Params())
    src = np.asarray(classes, dtype=np.uint8)
    threshold_m2 = max(0.0, p.min_noise_area_cm2) / 10000.0
    measured = wall_thickness_stats(src, resolution, ThicknessParams(small_area_m2=threshold_m2))
    occ = (src == OCCUPIED).astype(np.uint8)
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(occ, connectivity=8)
    area_by_label = {int(c["label"]): float(c["area_m2"]) for c in measured.get("components", [])}
    cat_by_label = {int(c["label"]): str(c["category"]) for c in measured.get("components", [])}
    thick_by_label = {int(c["label"]): float(c["thickness_median_m"])
                      for c in measured.get("components", [])}
    decisions: list[dict[str, Any]] = []
    remove_labels: list[int] = []
    for label in range(1, count):
        cells = int(stats[label, cv2.CC_STAT_AREA])
        area_m2 = area_by_label.get(label, cells * resolution ** 2)
        cat = cat_by_label.get(label, "obstacle")
        thickness_m = thick_by_label.get(label, 0.0)
        if cells <= 2:
            thickness_m = resolution
        decision, reason = "keep", "vật cản có nghĩa"
        if cat in ("long_wall", "overlap_candidate"):
            reason = "tường dài/liên tục — giữ topology"
        elif cat == "near_wall":
            reason = "vật sát tường — giữ"
        elif cat == "solid":
            reason = "khối đặc — giữ"
        elif p.small_obstacle_filter and area_m2 < threshold_m2 and thickness_m <= p.max_speck_thickness_m:
            decision = "remove"
            reason = f"nhiễu {area_m2 * 10000:.0f} cm² < {p.min_noise_area_cm2:.0f} cm²"
        elif area_m2 < threshold_m2:
            reason = f"vật nhỏ nhưng dày {thickness_m * 100:.1f} cm — giữ"
        rec = {
            "label": label,
            "area_m2": round(area_m2, 6),
            "area_cm2": round(area_m2 * 10000, 2),
            "thickness_m": round(thickness_m, 5),
            "category": cat,
            "decision": decision,
            "reason": reason,
            "centroid_px": [round(float(centroids[label][0]), 1), round(float(centroids[label][1]), 1)],
        }
        decisions.append(rec)
        if decision == "remove":
            remove_labels.append(label)
    remove_mask = np.isin(labels, remove_labels) if remove_labels else np.zeros(src.shape, dtype=bool)
    return {
        "components": decisions,
        "remove_labels": remove_labels,
        "remove_mask": remove_mask,
        "threshold_m2": threshold_m2,
        "remove_count": len(remove_labels),
        "remove_area_m2": round(float(sum(c["area_m2"] for c in decisions
                                          if c["decision"] == "remove")), 6),
    }


def _remove_specks(
    classes: np.ndarray, resolution: float, params: CleanV2Params
) -> tuple[np.ndarray, dict[str, Any]]:
    """Xoá nhiễu theo CC/m² đã phân loại; giữ tường mỏng, vật sát tường, vật đặc."""
    out = classes.copy()
    preview = preview_noise_components(classes, resolution, params)
    if not preview["remove_labels"]:
        return out, {
            "specks_removed": 0,
            "specks_kept": len(preview["components"]),
            "removed_components": [],
            "removed_area_m2": 0.0,
            "noise_preview": preview["components"],
        }
    occupied = (classes == OCCUPIED).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occupied, connectivity=8)
    isolation_px = _cells(params.speck_isolation_m, resolution)
    removed: list[dict[str, Any]] = []
    removed_labels: list[int] = []
    for label in preview["remove_labels"]:
        mask = labels == label
        y, x = int(stats[label, cv2.CC_STAT_TOP]), int(stats[label, cv2.CC_STAT_LEFT])
        h, w = int(stats[label, cv2.CC_STAT_HEIGHT]), int(stats[label, cv2.CC_STAT_WIDTH])
        y0, y1 = max(0, y - isolation_px), min(out.shape[0], y + h + isolation_px + 1)
        x0, x1 = max(0, x - isolation_px), min(out.shape[1], x + w + isolation_px + 1)
        neighbour = occupied[y0:y1, x0:x1].copy()
        neighbour[y - y0:y - y0 + h, x - x0:x - x0 + w][mask[y:y + h, x:x + w]] = 0
        if np.count_nonzero(neighbour):
            for rec in preview["components"]:
                if rec["label"] == label:
                    rec["decision"] = "keep"
                    rec["reason"] = "có vật cản khác trong bán kính cô lập"
            continue
        out[mask] = FREE
        removed_labels.append(label)
        removed.extend(c for c in preview["components"] if c["label"] == label)
    return out, {
        "specks_removed": len(removed_labels),
        "specks_kept": len(preview["components"]) - len(removed_labels),
        "removed_components": removed,
        "removed_area_m2": round(float(sum(c["area_m2"] for c in removed)), 6),
        "noise_preview": preview["components"],
    }


def _detect_drift(
    classes: np.ndarray, resolution: float, params: CleanV2Params
) -> dict[str, Any]:
    """Tìm cặp tường song song cách 10–30 cm — dấu loop-closure lệch, KHÔNG được gộp."""
    segments = wall_segments(classes == OCCUPIED, _cells(0.40, resolution))
    if len(segments) < 2:
        return {"drift_pairs": 0, "drift_points_px": []}
    pairs: list[tuple[float, tuple[float, float]]] = []
    for i in range(len(segments)):
        x1, y1, x2, y2, angle = segments[i]
        len_i = math.hypot(x2 - x1, y2 - y1)
        if len_i * resolution < 0.40:
            continue
        d_i = np.array([(x2 - x1) / max(len_i, 1e-9), (y2 - y1) / max(len_i, 1e-9)])
        n_i = np.array([-d_i[1], d_i[0]])
        mid_i = np.array([(x1 + x2) / 2.0, (y1 + y2) / 2.0])
        for j in range(i + 1, len(segments)):
            x3, y3, x4, y4, angle_j = segments[j]
            len_j = math.hypot(x4 - x3, y4 - y3)
            if len_j * resolution < 0.40:
                continue
            delta = abs((angle - angle_j + 90.0) % 180.0 - 90.0)
            if delta > params.drift_angle_tol_deg:
                continue
            d_j = np.array([(x4 - x3) / max(len_j, 1e-9), (y4 - y3) / max(len_j, 1e-9)])
            mid_j = np.array([(x3 + x4) / 2.0, (y3 + y4) / 2.0])
            distance = abs(float((mid_j - mid_i) @ n_i)) * resolution
            if not (params.drift_min_m <= distance <= params.drift_max_m):
                continue
            # chồng lấn dọc theo tường
            t_i = sorted([0.0, len_i])
            t_j = sorted([float((np.array([x3, y3]) - np.array([x1, y1])) @ d_i),
                          float((np.array([x4, y4]) - np.array([x1, y1])) @ d_i)])
            overlap = max(0.0, min(t_i[1], t_j[1]) - max(t_i[0], t_j[0])) / max(1e-9, min(len_i, len_j))
            if overlap < params.drift_min_overlap:
                continue
            pairs.append((distance, (float(mid_i[0]), float(mid_i[1]))))
    # gom cụm điểm gần nhau để không báo 20 lần cho cùng một bức tường
    points: list[tuple[float, float]] = []
    for _distance, point in pairs:
        if all(math.dist(point, p) > 0.25 / resolution for p in points):
            points.append(point)
    return {
        "drift_pairs": len(pairs),
        "drift_points_px": points[:6],
        "drift_max_m": max((d for d, _ in pairs), default=0.0),
    }


def _smooth_wall_contours(
    classes: np.ndarray, resolution: float, params: CleanV2Params
) -> tuple[np.ndarray, dict[str, Any]]:
    """Làm mịn biên tường mảnh bằng median 3×3, chỉ trên component mỏng (không đụng đồ đạc đặc)."""
    if not params.smooth_contours:
        return classes.copy(), {"contours_smoothed": 0, "contour_cells_changed": 0}
    out = classes.copy()
    occupied = (classes == OCCUPIED).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occupied, connectivity=8)
    solid_px = params.solid_thickness_m / resolution
    changed = 0
    smoothed = 0
    for label in range(1, count):
        mask = (labels == label).astype(np.uint8)
        thickness = 2.0 * float(cv2.distanceTransform(mask, cv2.DIST_L2, 5).max())
        if thickness > solid_px:
            continue
        blurred = cv2.medianBlur(mask * 255, 3)
        wall = blurred > 127
        # median có thể bào mất góc 1 ô; giữ lại phần lõi ban đầu rồi đóng 3×3
        wall = wall | (mask.astype(bool) & (cv2.erode(mask, np.ones((3, 3), np.uint8)) > 0))
        wall = cv2.morphologyEx(wall.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)).astype(bool)
        before = out == OCCUPIED
        out[labels == label] = FREE
        out[wall] = OCCUPIED
        changed += int(np.count_nonzero(before != (out == OCCUPIED)))
        smoothed += 1
    return out, {"contours_smoothed": smoothed, "contour_cells_changed": changed}


def _clean_once(
    classes: np.ndarray, resolution: float, params: CleanV2Params
) -> tuple[np.ndarray, dict[str, Any]]:
    report: dict[str, Any] = {}
    # 2026-11-22: xử lý vật đặc TRƯỚC clear_outside_walls — nếu không, lỗ nhỏ trong khối bị
    # coi là vùng trống không liền phòng và bị đổi thành CHƯA BIẾT trước khi kịp lấp.
    step, solid_fix = _fill_solid_holes(classes, resolution, params)
    report.update(solid_fix)
    step, fragments = _merge_fragments(step, resolution, params)
    report.update(fragments)

    if params.safe_exterior:
        step, outside = clear_outside_walls_preserve_regions(
            step,
            resolution,
            min_free_area_m2=params.exterior_min_free_m2,
            min_occupied_area_m2=params.exterior_min_occupied_m2,
        )
    else:
        step, outside = clear_outside_walls(step)
    report["outside_cells"] = outside

    step, specks = _remove_specks(step, resolution, params)
    report.update(specks)

    drift = _detect_drift(step, resolution, params)
    report.update(drift)

    # Nối khe ngắn trước khi gộp tường đôi; khe dài (cửa) không bị nối.
    gap = _cells(params.max_gap_m, resolution)
    thickness = _cells(params.wall_thickness_m, resolution)
    occupied = step == OCCUPIED
    bridged_mask, bridged = bridge_wall_gaps(occupied, gap + thickness + 2, thickness)
    step[bridged_mask & ~occupied] = OCCUPIED
    report["gap_cells_bridged"] = bridged

    # Gộp tường đôi ≤10 cm + nắn + làm đều 5 cm; uniform_walls giữ nguyên khối đặc >25 cm.
    step, walls = uniform_walls(
        step,
        resolution,
        thickness_cm=params.wall_thickness_m * 100.0,
        merge_cm=params.merge_double_wall_m * 100.0,
        solid_cm=params.solid_thickness_m * 100.0,
    )
    report["uniform_walls"] = walls

    # Lấp túi chưa biết, dọn đốm trống lạc — không nắn/gộp thêm.
    cleanup = CleanupParams(
        min_speck_cm2=0.0,
        gap_close_cm=0.0,
        straighten=False,
        wall_thickness_cm=0.0,
        fill_unknown_m2=params.fill_unknown_m2,
        free_speck_cm2=params.free_speck_m2 * 10000.0,
    )
    step, tail = auto_clean(step, resolution, cleanup)
    report["unknown_filled_m2"] = tail.get("unknown_filled_m2", 0.0)
    report["free_specks_removed"] = tail.get("free_specks_removed", 0)

    if params.vectorize_walls:
        from .wall_vectorize import VectorizeParams, trim_outer_shell, vectorize_walls, vectorize_walls_contour
        vector_params = VectorizeParams(
            epsilon_m=params.vector_epsilon_m,
            solid_m=params.solid_thickness_m,
            min_wall_m=params.vector_min_wall_m,
            spur_m=params.vector_spur_m,
            min_thickness_m=params.vector_min_thickness_m,
            max_thickness_m=params.vector_max_thickness_m,
            snap_deg=params.vector_snap_deg,
            contour_dilate_px=params.vector_contour_dilate_px,
            contour_dilate_m=params.vector_contour_dilate_m,
        )
        if params.vector_method == "skeleton":
            step, vec, polylines = vectorize_walls(step, resolution, vector_params)
        else:
            step, vec, polylines = vectorize_walls_contour(step, resolution, vector_params)
        report["vectorize"] = vec
        report["wall_polylines_px"] = [p.tolist() for p in polylines]
        if params.trim_outer_m > 0:
            step, trimmed = trim_outer_shell(step, resolution, params.trim_outer_m)
            report["outer_shell_trimmed"] = trimmed
        report.update({"contours_smoothed": 0, "contour_cells_changed": 0})
    else:
        step, smooth = _smooth_wall_contours(step, resolution, params)
        report.update(smooth)

    # 2026-11-22: giảm dày CÓ KIỂM SOÁT ở cuối pipeline (sau vectorize để không bị làm dày lại).
    # Chỉ đụng component tường dài/mảnh dày bất thường; guardrail ở clean_nav2_map_v2 vẫn áp dụng.
    step, thinning = reduce_wall_thickness(
        step,
        resolution,
        ThicknessReductionParams(
            target_thickness_m=params.target_wall_thickness_cm / 100.0,
            max_reduction_pct=params.max_wall_thickness_reduction_pct,
            min_wall_len_m=params.vector_min_wall_m,
            solid_thickness_m=params.solid_thickness_m,
            preserve_thin_walls=params.preserve_thin_walls,
            preserve_unknown=params.preserve_unknown,
        ),
    )
    report["wall_thinning"] = thinning
    return step, report


def clean_nav2_map_v2(
    classes: np.ndarray,
    resolution: float,
    params: CleanV2Params | None = None,
) -> CleanResult:
    """Làm sạch từ bản gốc, trả kết quả + bằng chứng; không bao giờ ghi file."""
    p = copy.deepcopy(params or CleanV2Params())
    src = np.asarray(classes, dtype=np.uint8).copy()
    if src.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")
    before_metrics = measure_map(src, resolution)
    current = src.copy()
    report: dict[str, Any] = {"params": p.as_dict()}
    if p.preview_wall_thickness or p.preview_removed_components:
        report["preview"] = {
            "wall_thickness_before": wall_thickness_stats(src, resolution),
            "noise": preview_noise_components(src, resolution, p)["components"],
        }
    current, step_report = _clean_once(current, resolution, p)
    report.update(step_report)
    report["wall_thickness_before"] = wall_thickness_stats(src, resolution)
    report["wall_thickness_after"] = wall_thickness_stats(current, resolution)
    report["iteration_cells_changed"] = int(np.count_nonzero(current != src))
    report["iterations"] = 1

    diff = diff_statistics(src, current)
    report["diff"] = diff
    gate = guardrail(
        src,
        current,
        resolution,
        max_free_change_pct=p.max_free_change_pct,
        max_occupied_change_pct=p.max_occupied_increase_pct,
        min_bottleneck_m=p.min_bottleneck_m,
        max_bottleneck_loss_m=p.max_bottleneck_loss_m,
        robot_radius_m=p.robot_radius_m,
    )
    report["guardrail"] = gate
    report["before"] = gate["before"]
    report["after"] = gate["after"]
    report["drift_points_px"] = report.get("drift_points_px", [])
    if not gate["ok"]:
        return CleanResult(
            classes=current,
            report=report,
            accepted=False,
            reasons=list(gate["reasons"]),
            diff=diff,
        )
    return CleanResult(classes=current, report=report, accepted=True, diff=diff)


def describe_clean_v2(result: CleanResult, resolution: float) -> str:
    """Một dòng trạng thái tiếng Việt cho tool chỉnh bản đồ."""
    if int(result.report.get("iteration_cells_changed", 0)) == 0:
        return "Map đã sạch — không đổi ô nào"
    r = result.report
    gate = r.get("guardrail", {})
    after = gate.get("after", {})
    before = gate.get("before", {})
    drift = int(r.get("drift_pairs", 0))
    text = (
        f"⚡ v2: đốm xoá {r.get('specks_removed', 0)} · nối khe {r.get('gap_cells_bridged', 0)} ô · "
        f"gộp tường đôi {r.get('uniform_walls', {}).get('merged_cells', 0)} ô · "
        f"tường nắn {r.get('uniform_walls', {}).get('thinned_cells', 0)} ô · "
        f"lấp lỗ đặc {r.get('object_holes_filled', 0)} · khe mảnh {r.get('solid_thin_cells', 0)} ô · "
        f"gộp mảnh vụn {r.get('fragments_merged', 0)} · "
        f"vector hoá {r.get('vectorize', {}).get('segments', 0)} đoạn "
        f"(ε {r.get('vectorize', {}).get('epsilon_px', '—')} px, {r.get('vectorize', {}).get('thickness_cells', '—')} ô) · "
        f"bỏ vỏ ngoài {r.get('outer_shell_trimmed', 0)} ô · "
        + (f"vùng robot đi được {gate['reach']['reach_before_m2']:.2f}→{gate['reach']['reach_after_m2']:.2f} m² · "
           if gate.get("reach") else
           f"hành lang p20 {before.get('bottleneck_p20_m', before.get('bottleneck_m', 0)):.2f}"
           f"→{after.get('bottleneck_p20_m', after.get('bottleneck_m', 0)):.2f} m · ")
        + f"trống {before.get('free_area_m2', 0):.2f}→{after.get('free_area_m2', 0):.2f} m²"
    )
    thin = r.get("wall_thinning", {})
    if thin:
        text += f" · giảm dày {thin.get('walls_thinned', 0)} tường/{thin.get('cells_removed', 0)} ô"
    before_t = r.get("wall_thickness_before", {}).get("summary", {})
    after_t = r.get("wall_thickness_after", {}).get("summary", {})
    if before_t and after_t:
        text += (f" · dày tường p50 {before_t.get('long_wall_median_m', 0):.3f}"
                 f"→{after_t.get('long_wall_median_m', 0):.3f} m")
    if drift:
        text += f" · ⚠ {drift} cặp tường lệch 10–30 cm (drift, không gộp)"
    if gate.get("warnings"):
        text += " · ⚠ " + "; ".join(gate["warnings"])
    if not result.accepted:
        text += " · ✖ bị chặn: " + "; ".join(result.reasons)
    return text
