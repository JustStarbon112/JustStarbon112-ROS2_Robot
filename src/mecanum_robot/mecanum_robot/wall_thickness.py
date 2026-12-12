"""2026-11-22 — Giảm độ dày tường CÓ KIỂM SOÁT cho occupancy map Nav2.

Khác với ``uniform_walls``/``vectorize_walls`` (dựng lại TOÀN BỘ tường), module này
chỉ chạm vào **từng component tường dài, mảnh, dày bất thường**:

* đo dày bằng ``distanceTransform`` cục bộ của chính component (xem ``map_quality``);
* tìm trục trung tâm tại các điểm cực đại distance transform (medial ridge) — KHÔNG
  skeletonize toàn map;
* bỏ các ô nằm xa trục hơn ``target/2 + margin``, với ngân sách tối đa
  ``max_reduction_pct`` diện tích component;
* giữ nguyên hướng, vị trí, đầu mút, giao điểm và khe cửa (mọi ô ridge được giữ);
* rollback ngay nếu phép bỏ làm component tường bị đứt hoặc tạo thêm vùng trống;
* ô vật cản bị bỏ → TRỐNG nếu có hàng xóm trống, otherwise CHƯA BIẾT (không tạo lối giả
  ra phía chưa biết).

Thuần numpy/OpenCV, tất định, không ghi file.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, asdict
from typing import Any

import cv2
import numpy as np

from .map_cleanup import FREE, OCCUPIED, UNKNOWN
from .map_quality import _thickness_samples


@dataclass
class ThicknessReductionParams:
    target_thickness_m: float = 0.03        # 3 cm = 2–3 ô ở 0.0125 m/px (cấu hình được)
    max_reduction_pct: float = 50.0         # trần diện tích mỗi component (UI cho phép đổi)
    min_wall_len_m: float = 0.40
    solid_thickness_m: float = 0.25         # dày hơn ⇒ vật đặc, KHÔNG đụng
    preserve_thin_walls: bool = True        # tường đã mảnh hơn target ⇒ giữ nguyên
    preserve_unknown: bool = True           # ô bỏ giáp chưa biết ⇒ trả CHƯA BIẾT
    max_mean_thickness_m: float = 0.15      # area/skeleton_length — lớn hơn ⇒ khối đặc, KHÔNG phải tường
    min_wall_aspect: float = 3.0            # bbox dài/ngắn — tường thẳng dài
    ring_fill_ratio: float = 1.5            # diện tích lấp lỗ / diện tích component — tường bao kín
    margin_cells: int = 0                   # 0 ⇒ dải đúng target; tăng nếu góc bị hở
    min_component_area_m2: float = 0.01
    max_walls: int = 200                    # giới hạn chi phí trên map lớn

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _disk(radius_px: float) -> np.ndarray:
    r = max(1, int(round(radius_px)))
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))


def _skeleton(mask: np.ndarray) -> np.ndarray:
    """Khung xương CỤC BỘ của đúng một component (không skeletonize toàn map)."""
    img = mask.astype(np.uint8) * 255
    if hasattr(cv2, "ximgproc"):
        return cv2.ximgproc.thinning(img) > 0
    from .map_cleanup import _thin as _fallback_thin
    return _fallback_thin(mask) > 0


def _component_count(mask: np.ndarray, min_area_px: int) -> int:
    n, _lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    if n <= 1:
        return max(0, n - 1)
    return int(np.count_nonzero(stats[1:, cv2.CC_STAT_AREA] >= min_area_px))


def reduce_wall_thickness(
    classes: np.ndarray,
    resolution: float,
    params: ThicknessReductionParams | None = None,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Trả (lớp ô mới, báo cáo). Không sửa mảng đầu vào.

    Báo cáo gồm danh sách component đã xử lý, số ô bỏ, lý do bỏ qua, và kiểm tra
    topology (số component tường trước/sau).
    """
    p = copy.deepcopy(params or ThicknessReductionParams())
    src = np.asarray(classes, dtype=np.uint8)
    out = src.copy()
    res = float(resolution)
    report: dict[str, Any] = {
        "params": p.as_dict(),
        "walls_examined": 0,
        "walls_thinned": 0,
        "cells_removed": 0,
        "components": [],
        "topology_ok": True,
        "reasons_skipped": {},
    }
    if res <= 0 or src.ndim != 2:
        report["topology_ok"] = False
        return out, report
    occ = (src == OCCUPIED).astype(np.uint8)
    if not occ.any():
        return out, report
    n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    if n <= 1:
        return out, report
    cell_m2 = res * res
    min_area_px = max(4, int(round(p.min_component_area_m2 / cell_m2)))
    occupied_components_before = n - 1
    walls_examined = 0
    for label in range(1, n):
        mask = (labels == label)
        area_px = int(stats[label, cv2.CC_STAT_AREA])
        if area_px < min_area_px:
            continue
        area_m2 = area_px * cell_m2
        w_px = int(stats[label, cv2.CC_STAT_WIDTH])
        h_px = int(stats[label, cv2.CC_STAT_HEIGHT])
        length_m = max(w_px, h_px) * res
        aspect = max(w_px, h_px) / max(1, min(w_px, h_px))
        contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        filled = np.zeros_like(mask, np.uint8)
        cv2.drawContours(filled, contours, -1, 1, thickness=-1)
        is_ring = float(filled.sum()) > float(mask.sum()) * p.ring_fill_ratio
        vals = _thickness_samples(mask.astype(np.uint8))
        if vals.size == 0:
            continue
        median_m = float(np.median(vals)) * res
        axis = _skeleton(mask)
        axis_len = int(axis.sum())
        if axis_len < 3:
            continue
        mean_thickness_m = area_px / axis_len * res       # diện tích / chiều dài trục
        if (median_m > p.solid_thickness_m or length_m < p.min_wall_len_m
                or mean_thickness_m > p.max_mean_thickness_m
                or (aspect < p.min_wall_aspect and not is_ring)):
            continue                      # vật đặc / vật cản nhỏ — không phải tường
        walls_examined += 1
        report["walls_examined"] += 1
        rec: dict[str, Any] = {
            "label": int(label),
            "length_m": round(length_m, 4),
            "area_m2": round(area_m2, 5),
            "mean_thickness_m": round(mean_thickness_m, 5),
            "aspect": round(aspect, 3),
            "is_ring": bool(is_ring),
            "thickness_before_m": round(median_m, 5),
            "thickness_after_m": round(median_m, 5),
            "cells_removed": 0,
            "action": "kept",
        }
        if p.preserve_thin_walls and median_m <= p.target_thickness_m * 1.05:
            rec["action"] = "already_thin"
            report["components"].append(rec)
            report["reasons_skipped"]["already_thin"] = report["reasons_skipped"].get("already_thin", 0) + 1
            continue
        if report["walls_thinned"] >= p.max_walls:
            rec["action"] = "limit_reached"
            report["components"].append(rec)
            continue

        # Trục trung tâm = khung xương CỤC BỘ của component (không đụng các component khác).
        center = axis.astype(np.uint8)
        center = cv2.morphologyEx(center, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        center &= mask.astype(np.uint8)     # CLOSE có thể đẩy 1 ô ra ngoài component
        ridge = center > 0
        target_px = max(1.0, p.target_thickness_m / res)
        budget = int(round(area_px * max(0.0, p.max_reduction_pct) / 100.0))
        if budget <= 0:
            rec["action"] = "zero_budget"
            report["components"].append(rec)
            continue
        # Không phình ra ngoài component gốc; giữ margin để không hở góc/đầu mút.
        orig_dilated = cv2.dilate(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        margin = max(0, int(p.margin_cells))
        half_max = max(target_px / 2.0, float(np.median(vals)) / 2.0) + 1.0
        before_parts = _component_count(mask, min_area_px)
        trial = mask.copy()
        chosen_radius = target_px / 2.0
        found = False
        for radius in np.arange(target_px / 2.0, half_max + 1.5, 0.5):
            band = (cv2.dilate(center, _disk(radius + margin)) > 0) & orig_dilated
            candidate = mask & ~band
            if int(candidate.sum()) > budget or not band.any():
                continue                      # quá ngân sách ⇒ thử dải dày hơn
            candidate_trial = mask & band
            parts = _component_count(candidate_trial, min_area_px)
            if parts <= before_parts and np.array_equal(candidate_trial & ridge, ridge):
                trial = candidate_trial
                chosen_radius = float(radius)
                found = True
                break
        if not found:
            rec["action"] = "topology_rejected"
            report["components"].append(rec)
            report["topology_ok"] = False
            report["reasons_skipped"]["topology_rejected"] = \
                report["reasons_skipped"].get("topology_rejected", 0) + 1
            continue
        remove = mask & ~trial
        if not remove.any():
            rec["action"] = "already_target"
            report["components"].append(rec)
            report["reasons_skipped"]["already_target"] = report["reasons_skipped"].get("already_target", 0) + 1
            continue

        # Cổng topology: không được đứt component, không được mất đầu mút/giao điểm.
        after_parts = _component_count(trial, min_area_px)
        if after_parts > before_parts or after_parts == 0:
            rec["action"] = "topology_rejected"
            report["components"].append(rec)
            report["topology_ok"] = False
            report["reasons_skipped"]["topology_rejected"] = \
                report["reasons_skipped"].get("topology_rejected", 0) + 1
            continue
        # Mọi ô ridge phải còn lại (giữ hướng/góc/giao/khe).
        if not np.array_equal(trial & ridge, ridge):
            rec["action"] = "axis_rejected"
            report["components"].append(rec)
            continue

        near_free = cv2.dilate((src == FREE).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        converted_free = remove & near_free
        converted_unknown = remove & ~near_free
        out[converted_free] = FREE
        out[converted_unknown] = UNKNOWN if p.preserve_unknown else FREE
        after_vals = _thickness_samples(trial.astype(np.uint8))
        rec.update({
            "action": "thinned",
            "cells_removed": int(remove.sum()),
            "axis_radius_px": round(chosen_radius, 2),
            "cells_to_free": int(converted_free.sum()),
            "cells_to_unknown": int(converted_unknown.sum()),
            "thickness_after_m": round(float(np.median(after_vals)) * res, 5) if after_vals.size else 0.0,
            "parts_before": int(before_parts),
            "parts_after": int(after_parts),
        })
        report["components"].append(rec)
        report["walls_thinned"] += 1
        report["cells_removed"] += int(remove.sum())

    _n2, _l2, _s2, _ = cv2.connectedComponentsWithStats((out == OCCUPIED).astype(np.uint8), connectivity=8)
    report["occupied_components_before"] = int(occupied_components_before)
    report["occupied_components_after"] = int(_n2 - 1)
    if _n2 - 1 > occupied_components_before:
        report["topology_ok"] = False
        report["reasons_skipped"]["global_topology"] = \
            report["reasons_skipped"].get("global_topology", 0) + 1
    return out, report


def describe_thickness_reduction(report: dict[str, Any]) -> str:
    """Một dòng tiếng Việt cho popup preview/xác nhận."""
    return (
        f"tường xét {report.get('walls_examined', 0)} · giảm dày {report.get('walls_thinned', 0)} component · "
        f"bỏ {report.get('cells_removed', 0)} ô · topology "
        f"{'OK' if report.get('topology_ok') else '⚠ CẦN KIỂM TRA'}"
    )
