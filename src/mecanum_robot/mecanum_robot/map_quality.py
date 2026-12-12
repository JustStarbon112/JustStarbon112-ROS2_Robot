"""Đo chất lượng occupancy map và cổng an toàn trước khi cho phép lưu.

Các chỉ số ở đây là bằng chứng khách quan cho việc "map sạch hơn" — không dùng
cảm giác. Mọi ngưỡng đều có thể truyền vào; mặc định lấy theo map nhà 4×4.5 m
của dự án (0.0125 m/px, tường 5–10 cm).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, asdict
from typing import Any

import cv2
import numpy as np

from .map_cleanup import FREE, OCCUPIED, UNKNOWN


@dataclass
class MapMetrics:
    width: int
    height: int
    resolution: float
    free_cells: int
    unknown_cells: int
    occupied_cells: int
    free_area_m2: float
    unknown_area_m2: float
    occupied_area_m2: float
    free_components: int
    largest_free_area_m2: float
    bottleneck_m: float
    bottleneck_p20_m: float
    bottleneck_p10_m: float
    roughness: float

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _largest_component(mask: np.ndarray) -> tuple[np.ndarray, int]:
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        mask.astype(np.uint8), connectivity=8
    )
    if count <= 1:
        return np.zeros_like(mask, dtype=bool), 0
    areas = stats[1:, cv2.CC_STAT_AREA]
    index = int(np.argmax(areas)) + 1
    return labels == index, int(areas[index - 1])


def measure_bottleneck(free_mask: np.ndarray, resolution: float, percentile: float = 20.0) -> float:
    """Ước lượng bề rộng hành lang hẹp nhất trong vùng trống lớn nhất.

    Dùng khoảng cách tới vật cản tại các điểm "ridge" (đỉnh của distance
    transform). Bách phân vị 20 % đại diện cho hành lang chính; các nhánh cụt
    rộng 7–20 cm trong góc phòng không được coi là lối đi chính. Bách phân vị
    10 % chỉ dùng để báo "túi hẹp", không chặn.
    """
    if not free_mask.any():
        return 0.0
    largest, _ = _largest_component(free_mask)
    if not largest.any():
        return 0.0
    distance = cv2.distanceTransform(largest.astype(np.uint8), cv2.DIST_L2, 5)
    if float(distance.max()) <= 0.0:
        return 0.0
    ridge = (distance >= cv2.dilate(distance, np.ones((5, 5), np.uint8)) - 1e-6) & (distance > 1.0)
    values = distance[ridge] * 2.0 * resolution
    if values.size == 0:
        return 0.0
    return float(np.percentile(values, float(percentile)))


def measure_roughness(occupied: np.ndarray) -> float:
    """Độ gồ ghề tương đối: chu vi / sqrt(diện tích).

    Tường phẳng, đặc có trị số thấp; bậc thang răng cưa làm chu vi tăng nên
    trị số tăng. Chỉ dùng để so sánh trước/sau, không phải đơn vị vật lý.
    """
    contours, _ = cv2.findContours(occupied.astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    perimeter = sum(cv2.arcLength(c, True) for c in contours if len(c) >= 3)
    area = float(np.count_nonzero(occupied))
    if area <= 0:
        return 0.0
    return float(perimeter / math.sqrt(area))


def measure_map(classes: np.ndarray, resolution: float) -> MapMetrics:
    if classes.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")
    height, width = classes.shape
    free = classes == FREE
    occupied = classes == OCCUPIED
    unknown = ~free & ~occupied
    count, _labels, stats, _ = cv2.connectedComponentsWithStats(free.astype(np.uint8), connectivity=8)
    free_components = max(0, count - 1)
    largest_area = 0
    if free_components:
        largest_area = int(stats[1:, cv2.CC_STAT_AREA].max())
    area_px = resolution * resolution
    main = measure_bottleneck(free, resolution, 20.0)
    narrow = measure_bottleneck(free, resolution, 10.0)
    return MapMetrics(
        width=width,
        height=height,
        resolution=resolution,
        free_cells=int(free.sum()),
        unknown_cells=int(unknown.sum()),
        occupied_cells=int(occupied.sum()),
        free_area_m2=float(free.sum()) * area_px,
        unknown_area_m2=float(unknown.sum()) * area_px,
        occupied_area_m2=float(occupied.sum()) * area_px,
        free_components=free_components,
        largest_free_area_m2=float(largest_area) * area_px,
        bottleneck_m=main,
        bottleneck_p20_m=main,
        bottleneck_p10_m=narrow,
        roughness=measure_roughness(occupied),
    )


def diff_statistics(before: np.ndarray, after: np.ndarray) -> dict[str, int]:
    removed_occ = (before == OCCUPIED) & (after != OCCUPIED)
    added_occ = (before != OCCUPIED) & (after == OCCUPIED)
    unknown_to_free = (before == UNKNOWN) & (after == FREE)
    free_to_unknown = (before == FREE) & (after == UNKNOWN)
    free_to_occ = (before == FREE) & (after == OCCUPIED)
    return {
        "removed_occupied_cells": int(removed_occ.sum()),
        "added_occupied_cells": int(added_occ.sum()),
        "unknown_to_free_cells": int(unknown_to_free.sum()),
        "free_to_unknown_cells": int(free_to_unknown.sum()),
        "free_to_occupied_cells": int(free_to_occ.sum()),
        "changed_cells": int(np.count_nonzero(before != after)),
    }


def robot_reachable(classes: np.ndarray, resolution: float, radius_m: float = 0.14) -> np.ndarray:
    """Ô TÂM robot đặt được: vùng trống co theo bán kính nội tiếp footprint (thân xe không chạm vật cản / chưa biết)."""
    free = (np.asarray(classes) == FREE).astype(np.uint8)
    k = max(1, int(round(radius_m / resolution)))
    return cv2.erode(free, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)),
                     borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)


def reachability_check(before: np.ndarray, after: np.ndarray, resolution: float, radius_m: float = 0.14,
                       max_area_loss_pct: float = 3.0, max_lost_pct: float = 2.0) -> dict[str, Any]:
    """ADR-052: cổng an toàn theo ROBOT — thay "hành lang hẹp nhất" (thống kê toàn map, báo động giả khi vector hoá tạo khe nhỏ sát tường).

    Chặn khi: vùng robot đi được liền lớn nhất teo > ``max_area_loss_pct`` %, số vùng tăng (lối bị cắt), hoặc > ``max_lost_pct`` %
    ô tâm robot đặt được trước đây thành không đặt được."""
    rb, ra = robot_reachable(before, resolution, radius_m), robot_reachable(after, resolution, radius_m)
    cell = resolution * resolution

    def comps(mask):
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        areas = stats[1:, cv2.CC_STAT_AREA] if n > 1 else np.zeros(0)
        big = areas[areas * cell >= 0.05]                 # bỏ túi < 0.05 m² (góc chết)
        return len(big), float(areas.max() * cell) if areas.size else 0.0

    nb, ab = comps(rb)
    na, aa = comps(ra)
    # Mép tường vẽ lại lệch 1–2 cm làm hụt một dải mỏng ở rìa ⇒ không tính; chỉ đếm chỗ mất XA vùng còn đi được > 3 cm (thật sự bị chặn).
    if ra.any():
        dist_to_after = cv2.distanceTransform((~ra).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    else:
        dist_to_after = np.full(ra.shape, np.inf)
    lost = float(np.count_nonzero(rb & ~ra & (dist_to_after > 0.03))) / max(1, int(rb.sum())) * 100.0
    reasons = []
    if ab > 0 and aa < ab * (1.0 - max_area_loss_pct / 100.0):
        reasons.append(f"vùng robot đi được teo {ab:.2f}→{aa:.2f} m² (>{max_area_loss_pct:g}%)")
    if na > nb:
        reasons.append(f"lối đi bị cắt: {nb}→{na} vùng robot đi được")
    if lost > max_lost_pct and (ab <= 0 or aa < ab * (1.0 - max_area_loss_pct / 100.0)):
        reasons.append(f"{lost:.1f}% chỗ robot từng đứng được bị chặn (>{max_lost_pct:g}%)")
    return {"ok": not reasons, "reasons": reasons, "reach_before_m2": round(ab, 3), "reach_after_m2": round(aa, 3),
            "regions_before": nb, "regions_after": na, "lost_pct": round(lost, 2), "radius_m": radius_m}


def guardrail(
    before: np.ndarray,
    after: np.ndarray,
    resolution: float,
    *,
    max_free_change_pct: float = 8.0,
    max_occupied_change_pct: float = 15.0,
    max_bottleneck_loss_m: float = 0.05,
    min_bottleneck_m: float | None = 0.30,
    robot_radius_m: float | None = None,
) -> dict[str, Any]:
    """Kiểm tra kết quả làm sạch có phá cấu trúc map không.

    Trả về ``ok`` + ``reasons`` + ``warnings`` + số liệu trước/sau. Không tự sửa gì.

    Cổng hành lang dùng **p20** (hành lang chính), chỉ chặn khi map gốc vốn đủ
    rộng (``before >= min_bottleneck_m``) và bản sạch làm hẹp đi quá
    ``max_bottleneck_loss_m``. Map gốc vốn đã hẹp ⇒ chỉ cảnh báo, không chặn oan.
    """
    b = measure_map(before, resolution)
    a = measure_map(after, resolution)
    reasons: list[str] = []
    warnings: list[str] = []
    if b.free_area_m2 > 0:
        free_change = 100.0 * (a.free_area_m2 - b.free_area_m2) / b.free_area_m2
    else:
        free_change = 0.0
    if abs(free_change) > max_free_change_pct:
        reasons.append(
            f"diện tích trống đổi {free_change:+.1f}% (giới hạn ±{max_free_change_pct:g}%)"
        )
    if b.occupied_area_m2 > 0:
        occ_change = 100.0 * (a.occupied_area_m2 - b.occupied_area_m2) / b.occupied_area_m2
    else:
        occ_change = 0.0
    if occ_change > max_occupied_change_pct:
        reasons.append(
            f"diện tích vật cản tăng {occ_change:+.1f}% (giới hạn +{max_occupied_change_pct:g}%)"
        )
    if b.largest_free_area_m2 > 0 and a.largest_free_area_m2 < b.largest_free_area_m2 * 0.95:
        loss = 100.0 * (1.0 - a.largest_free_area_m2 / b.largest_free_area_m2)
        reasons.append(f"vùng trống lớn nhất teo {loss:.1f}% (>5%)")
    reach = None
    if robot_radius_m is not None:
        # ADR-052: có bán kính robot ⇒ kiểm lối đi theo robot; "hành lang hẹp nhất" chỉ để báo cáo.
        reach = reachability_check(before, after, resolution, robot_radius_m)
        reasons.extend(reach["reasons"])
    if b.bottleneck_p20_m >= (0.30 if min_bottleneck_m is None else min_bottleneck_m) \
            and a.bottleneck_p20_m < b.bottleneck_p20_m - max_bottleneck_loss_m:
        reasons.append(
            f"hành lang chính hẹp đi {b.bottleneck_p20_m - a.bottleneck_p20_m:.2f} m "
            f"(giới hạn {max_bottleneck_loss_m:.2f} m)"
        )
    elif a.bottleneck_p20_m < 0.30:
        warnings.append(
            f"hành lang chính còn {a.bottleneck_p20_m:.2f} m (<0.30 m) — kiểm tra thực tế trước khi chạy"
        )
    if b.bottleneck_p10_m - a.bottleneck_p10_m > max_bottleneck_loss_m:
        warnings.append(
            f"túi hẹp p10 hẹp đi {b.bottleneck_p10_m - a.bottleneck_p10_m:.2f} m (không chặn)"
        )
    return {
        "ok": not reasons,
        "reasons": reasons,
        "warnings": warnings,
        "free_change_pct": free_change,
        "occupied_change_pct": occ_change,
        "before": b.as_dict(),
        "after": a.as_dict(),
        "corridor": {
            "before_p20_m": round(b.bottleneck_p20_m, 3),
            "after_p20_m": round(a.bottleneck_p20_m, 3),
            "before_p10_m": round(b.bottleneck_p10_m, 3),
            "after_p10_m": round(a.bottleneck_p10_m, 3),
            "max_loss_m": max_bottleneck_loss_m,
        },
        "diff": diff_statistics(before, after),
        "reach": reach,
    }


def diff_rgb(before: np.ndarray, after: np.ndarray) -> np.ndarray:
    """Ảnh RGB trực quan: xám = giữ nguyên, đỏ = bỏ tường, xanh = thêm tường, lam = unknown→free."""
    rgb = np.empty((*before.shape, 3), dtype=np.uint8)
    rgb[before == FREE] = (232, 232, 232)
    rgb[before == UNKNOWN] = (128, 140, 140)
    rgb[before == OCCUPIED] = (45, 45, 45)
    other = ~np.isin(before, (FREE, UNKNOWN, OCCUPIED))
    rgb[other] = (180, 180, 180)
    rgb[(before == OCCUPIED) & (after != OCCUPIED)] = (220, 55, 55)
    rgb[(before != OCCUPIED) & (after == OCCUPIED)] = (35, 185, 85)
    rgb[(before == UNKNOWN) & (after == FREE)] = (50, 120, 225)
    return rgb


# ---------------------------------------------------------------------------
# 2026-11-22: đo độ dày tường theo component (phục vụ giảm dày CÓ KIỂM SOÁT).
# Chỉ ĐO, không sửa lớp ô — mọi thay đổi nằm ở wall_thickness.py.
# ---------------------------------------------------------------------------


@dataclass
class ThicknessParams:
    """Ngưỡng phân loại component khi đo độ dày."""

    min_wall_len_m: float = 0.40          # dài hơn ⇒ ứng viên tường
    min_wall_area_m2: float = 0.01        # loại nhiễu 1–2 ô
    solid_thickness_m: float = 0.25       # dày hơn ⇒ vật đặc, KHÔNG phải tường
    small_area_m2: float = 0.02           # nhỏ hơn ⇒ vật cản nhỏ
    near_wall_m: float = 0.10             # gần tường ⇒ vật sát tường
    overlap_max_m: float = 0.30           # hai tường song song gần nhau ⇒ nghi ngờ drift/scan chồng


def _thickness_samples(mask: np.ndarray) -> np.ndarray:
    """2·distanceTransform tại các điểm cực đại locally (medial ridge) của component.

    Lấy ridge thay vì mọi ô để một bức tường dày đều cho phân bố hẹp, không bị
    lây các ô sát biên (dt nhỏ). Rớt lại toàn bộ ô dt>0 nếu ridge quá ít.
    """
    dt = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    if not dt.any():
        return np.zeros(0, dtype=np.float64)
    ridge = (dt >= cv2.dilate(dt, np.ones((3, 3), np.uint8)) - 1e-6) & (dt > 0.4)
    vals = 2.0 * dt[ridge]
    if vals.size < 3:
        vals = 2.0 * dt[dt > 0]
    return vals.astype(np.float64)


def _stats(values: np.ndarray, resolution: float) -> dict[str, float]:
    if values.size == 0:
        return {k: 0.0 for k in ("n", "mean_m", "median_m", "p90_m", "max_m",
                                 "mean_px", "median_px", "p90_px", "max_px")}
    return {
        "n": int(values.size),
        "mean_m": round(float(values.mean()) * resolution, 5),
        "median_m": round(float(np.median(values)) * resolution, 5),
        "p90_m": round(float(np.percentile(values, 90)) * resolution, 5),
        "max_m": round(float(values.max()) * resolution, 5),
        "mean_px": round(float(values.mean()), 3),
        "median_px": round(float(np.median(values)), 3),
        "p90_px": round(float(np.percentile(values, 90)), 3),
        "max_px": round(float(values.max()), 3),
    }


def wall_thickness_stats(classes: np.ndarray, resolution: float,
                         params: ThicknessParams | None = None) -> dict[str, Any]:
    """Đo mean/median/p90/max độ dày (px + mét) cho TỪNG component vật cản.

    Phân loại: ``solid`` (đồ đặc), ``long_wall`` (tường dài mảnh), ``obstacle``,
    ``small_obstacle``, ``near_wall`` (sát tường), ``overlap_candidate`` (song song
    gần một tường khác — nghi ngờ scan chồng/loop-closure drift). Không phải component
    nào cũng là tường: report tách riêng để không "cắt nhầm" đồ vật thật.
    """
    p = params or ThicknessParams()
    res = float(resolution)
    occ = (np.asarray(classes) == OCCUPIED).astype(np.uint8)
    out: dict[str, Any] = {
        "resolution_m": res,
        "components": [],
        "categories": {},
        "stats": {},
        "overlap_pairs": 0,
    }
    if not occ.any() or res <= 0:
        return out
    n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    if n <= 1:
        return out
    cell_m2 = res * res
    long_walls: list[dict[str, Any]] = []

    def angle_of(mask: np.ndarray) -> float:
        pts = np.column_stack(np.nonzero(mask))[:, ::-1].astype(np.float32)
        if len(pts) < 5:
            return 0.0
        rect = cv2.minAreaRect(pts)
        w, h = rect[1]
        angle = float(rect[2])
        return (angle + 90.0) % 180.0 if w < h else angle % 180.0

    for label in range(1, n):
        mask = labels == label
        area_m2 = float(stats[label, cv2.CC_STAT_AREA]) * cell_m2
        w_px = int(stats[label, cv2.CC_STAT_WIDTH])
        h_px = int(stats[label, cv2.CC_STAT_HEIGHT])
        length_m = max(w_px, h_px) * res
        vals = _thickness_samples(mask.astype(np.uint8))
        st = _stats(vals, res)
        thickness = st["median_m"] or (2.0 * float(cv2.distanceTransform(
            mask.astype(np.uint8), cv2.DIST_L2, 5).max()) * res)
        category = "obstacle"
        if thickness > p.solid_thickness_m:
            category = "solid"
        elif length_m >= p.min_wall_len_m and area_m2 >= p.min_wall_area_m2:
            category = "long_wall"
        elif area_m2 <= p.small_area_m2:
            category = "small_obstacle"
        # Khoảng cách tới component KHÁC (loại chính nó) — dùng để nhận vật sát tường
        # mà không gộp nhầm với khoảng cách tới vùng trống.
        other_mask = occ & ~mask
        if other_mask.any():
            dist_to_other = cv2.distanceTransform((1 - other_mask).astype(np.uint8), cv2.DIST_L2, 5)
            near_m = float(dist_to_other[mask].min()) * res
        else:
            near_m = float("inf")
        if np.isfinite(near_m) and near_m <= p.near_wall_m \
                and category in ("small_obstacle", "obstacle"):
            category = "near_wall"
        rec = {
            "label": int(label),
            "area_m2": round(area_m2, 5),
            "length_m": round(length_m, 4),
            "thickness_median_m": round(float(thickness), 5),
            "thickness_max_m": st["max_m"],
            "thickness_p90_m": st["p90_m"],
            "thickness_mean_m": st["mean_m"],
            "category": category,
            "nearest_other_m": None if not np.isfinite(near_m) else round(near_m, 4),
            "bbox_px": [int(stats[label, cv2.CC_STAT_LEFT]), int(stats[label, cv2.CC_STAT_TOP]), w_px, h_px],
        }
        out["components"].append(rec)
        if category == "long_wall":
            long_walls.append({"mask": mask, "angle": angle_of(mask), "rec": rec})

    # Cặp tường song song, gần nhau ⇒ scan chồng / drift (chỉ CẢNH BÁO).
    overlap = 0
    for i in range(len(long_walls)):
        a = long_walls[i]
        for b in long_walls[i + 1:]:
            delta = abs((a["angle"] - b["angle"] + 90.0) % 180.0 - 90.0)
            if delta > 8.0:
                continue
            gap = float(cv2.distanceTransform((~a["mask"]).astype(np.uint8), cv2.DIST_L2, 5)[b["mask"]].min()) * res
            if gap <= p.overlap_max_m:
                overlap += 1
                if a["rec"]["category"] == "long_wall":
                    a["rec"]["category"] = "overlap_candidate"
                if b["rec"]["category"] == "long_wall":
                    b["rec"]["category"] = "overlap_candidate"
    out["overlap_pairs"] = overlap

    by_cat: dict[str, list[np.ndarray]] = {}
    for label_rec in out["components"]:
        mask = labels == label_rec["label"]
        vals = _thickness_samples(mask.astype(np.uint8))
        by_cat.setdefault(label_rec["category"], []).append(vals)
    for cat, arrays in by_cat.items():
        flat = np.concatenate(arrays) if arrays else np.zeros(0)
        out["stats"][cat] = _stats(flat, res)
        out["categories"][cat] = len(arrays)
    walls = out["stats"].get("long_wall", _stats(np.zeros(0), res))
    out["summary"] = {
        "long_wall_mean_m": walls["mean_m"],
        "long_wall_median_m": walls["median_m"],
        "long_wall_p90_m": walls["p90_m"],
        "long_wall_max_m": walls["max_m"],
        "overlap_pairs": overlap,
        "component_count": len(out["components"]),
    }
    return out


def describe_thickness(stats: dict[str, Any]) -> str:
    """Một dòng tiếng Việt cho tool chỉnh bản đồ / báo cáo."""
    if not stats.get("components"):
        return "Không có ô vật cản để đo độ dày"
    s = stats["summary"]
    parts = [f"độ dày tường trung vị {s['long_wall_median_m']:.3f} m",
             f"p90 {s['long_wall_p90_m']:.3f} m",
             f"max {s['long_wall_max_m']:.3f} m"]
    cats = stats.get("categories", {})
    parts.append(" ".join(f"{k} {v}" for k, v in sorted(cats.items())))
    if s.get("overlap_pairs"):
        parts.append(f"⚠ {s['overlap_pairs']} cặp tường song song gần nhau")
    return " · ".join(parts)
