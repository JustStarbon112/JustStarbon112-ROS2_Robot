"""One-shot SLAM map cleaning pipeline used by the SAS pre-navigation editor.

The editor historically exposed seven independent cleanup buttons.  Each one
ran a single primitive from ``map_cleanup`` / ``map_cleanup_v2`` and the
operator had to know the correct order.  This module wraps the proven v2
pipeline in a single, deterministic operation that always starts from the
caller's committed map.

Important properties:

* no file I/O;
* one pass from the input array, never from a previous preview;
* all thresholds are physical metres / square metres and are converted with
  the real YAML resolution by the lower-level functions;
* the caller keeps map dimensions, resolution, origin, thresholds and
  virtual/keep-out data;
* a guardrail rejects candidates that destroy free space or passages.

The wrapper is intentionally thin: the tested primitives stay in
``map_cleanup`` / ``map_cleanup_v2`` so other callers keep their behaviour.
"""

from __future__ import annotations

from typing import Any, Mapping

import numpy as np

import cv2

from .map_cleanup import FREE, OCCUPIED, UNKNOWN, clear_outside_walls_preserve_regions
from .map_cleanup_v2 import CleanResult, CleanV2Params, clean_nav2_map_v2
from .map_quality import diff_statistics


def _num(value: Any, default: float, *, low: float, high: float, name: str) -> float:
    if value is None:
        return float(default)
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} phải là số") from exc
    if not (low <= number <= high):
        raise ValueError(f"{name} phải trong [{low}, {high}]")
    return number


def _params_from_options(options: Mapping[str, Any] | None) -> CleanV2Params:
    """Map the editor payload to the proven v2 parameters.

    The editor sends centimetres for fields whose labels show ``cm``.  Keep the
    conversion here so the algorithm only sees SI units.
    """
    opts = options if isinstance(options, Mapping) else {}
    defaults = CleanV2Params()
    return CleanV2Params(
        min_noise_area_cm2=_num(
            opts.get("min_noise_area_cm2"), defaults.min_noise_area_cm2,
            low=1.0, high=100000.0, name="min_noise_area_cm2",
        ),
        max_speck_thickness_m=_num(
            opts.get("max_speck_thickness_cm"), defaults.max_speck_thickness_m * 100.0,
            low=0.5, high=100.0, name="max_speck_thickness_cm",
        ) / 100.0,
        speck_isolation_m=_num(
            opts.get("speck_isolation_cm"), defaults.speck_isolation_m * 100.0,
            low=0.0, high=100.0, name="speck_isolation_cm",
        ) / 100.0,
        max_gap_m=_num(
            opts.get("max_gap_m"), defaults.max_gap_m,
            low=0.01, high=2.0, name="max_gap_m",
        ),
        merge_double_wall_m=_num(
            opts.get("merge_double_wall_cm"), defaults.merge_double_wall_m * 100.0,
            low=1.0, high=100.0, name="merge_double_wall_cm",
        ) / 100.0,
        solid_thickness_m=_num(
            opts.get("solid_wall_cm"), defaults.solid_thickness_m * 100.0,
            low=5.0, high=200.0, name="solid_wall_cm",
        ) / 100.0,
        wall_thickness_m=defaults.wall_thickness_m,
        target_wall_thickness_cm=_num(
            opts.get("target_wall_thickness_cm"), defaults.target_wall_thickness_cm,
            low=1.0, high=30.0, name="target_wall_thickness_cm",
        ),
        max_wall_thickness_reduction_pct=_num(
            opts.get("max_reduction_pct"), defaults.max_wall_thickness_reduction_pct,
            low=1.0, high=90.0, name="max_reduction_pct",
        ),
        fill_unknown_m2=_num(
            opts.get("fill_unknown_m2"), defaults.fill_unknown_m2,
            low=0.01, high=50.0, name="fill_unknown_m2",
        ),
        free_speck_m2=_num(
            opts.get("free_speck_cm2"), defaults.free_speck_m2,
            low=0.01, high=50.0, name="free_speck_cm2",
        ),
        # New editor pipeline uses the conservative exterior cleanup so a
        # legitimate disconnected room is not erased merely because it is not
        # the largest free component.
        safe_exterior=True,
        preserve_unknown=bool(opts.get("preserve_unknown", defaults.preserve_unknown)),
    )


def _stage_rows(report: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Small, UI-friendly stage table derived from the v2 report."""
    rows: list[dict[str, Any]] = []

    def add(name: str, label: str, changed: int, detail: str) -> None:
        rows.append(
            {
                "stage": name,
                "label": label,
                "changed_cells": int(max(0, changed)),
                "detail": detail,
            }
        )

    add("noise", "Lọc nhiễu", int(report.get("specks_removed", 0)),
        "đốm vật cản nhỏ")
    add("unknown", "Lấp unknown có kiểm soát", 0,
        f"{float(report.get('unknown_filled_m2', 0.0)):.3f} m²; "
        f"free speck {int(report.get('free_specks_removed', 0))}")
    add("gaps", "Nối khe tường", int(report.get("gap_cells_bridged", 0)),
        "ô được nối")
    uniform = report.get("uniform_walls") if isinstance(report.get("uniform_walls"), dict) else {}
    add("duplicate", "Gộp tường đôi", int(uniform.get("merged_cells", 0)),
        f"{int(report.get('drift_pairs', 0))} cặp drift 10–30 cm chỉ cảnh báo")
    thinning = report.get("wall_thinning") if isinstance(report.get("wall_thinning"), dict) else {}
    add("thickness", "Hiệu chỉnh độ dày", int(thinning.get("cells_removed", 0)),
        f"{int(thinning.get('walls_thinned', 0))} tường")
    add("smooth", "Làm mịn biên", int(report.get("contour_cells_changed", 0)),
        f"{int(report.get('contours_smoothed', 0))} biên")
    vector = report.get("vectorize") if isinstance(report.get("vectorize"), dict) else {}
    add("regularize", "Chuẩn hóa hình học", int(vector.get("segments", 0)),
        f"ε {vector.get('epsilon_px', '—')} px")
    add("exterior", "Dọn ngoài tường", int(report.get("outside_cells", 0)),
        "chỉ bỏ đốm nhỏ/vùng ngoài, giữ phòng hợp lệ")
    add("internal", "Dọn vật cản nội bộ", int(report.get("object_hole_cells", 0))
        + int(report.get("solid_thin_cells", 0))
        + int(report.get("fragment_cells_bridged", 0)),
        f"lỗ {int(report.get('object_holes_filled', 0))}; "
        f"mảnh gộp {int(report.get('fragments_merged', 0))}")
    gate = report.get("guardrail") if isinstance(report.get("guardrail"), dict) else {}
    add("validation", "Kiểm tra an toàn", 0,
        "PASS" if gate.get("ok", False) else "BLOCKED: " + "; ".join(gate.get("reasons", [])))
    return rows


def run_clean_pipeline(
    classes: np.ndarray,
    resolution: float,
    options: Mapping[str, Any] | None = None,
) -> CleanResult:
    """Run the complete ordered cleanup from the committed source map.

    The return value is a ``CleanResult`` for compatibility with the existing
    editor API.  ``report["pipeline_stages"]`` is added for the one-button UI.
    """
    if float(resolution) <= 0:
        raise ValueError("resolution phải > 0")
    params = _params_from_options(options)
    result = clean_nav2_map_v2(np.asarray(classes, dtype=np.uint8), float(resolution), params)
    report = dict(result.report)
    report["pipeline"] = {
        "version": 1,
        "single_pass": True,
        "source": "committed_map",
        "stages": _stage_rows(report),
    }
    report["pipeline_stages"] = report["pipeline"]["stages"]
    return CleanResult(
        classes=result.classes,
        report=report,
        accepted=result.accepted,
        reasons=list(result.reasons),
        diff=dict(result.diff),
    )


def run_outside_clean_pipeline(
    classes: np.ndarray,
    resolution: float,
    options: Mapping[str, Any] | None = None,
) -> CleanResult:
    """Chỉ dọn ngoài tường; mọi ô bên trong map phải giữ nguyên tuyệt đối.

    This is intentionally *not* the historical auto pipeline.  A bottle,
    chair leg or other small static obstacle inside the room is real map data;
    removing it makes the map lie to Nav2.  The conservative exterior helper
    keeps every substantial free room and every occupied component touching
    that room, while only turning outside laser leakage into UNKNOWN.
    """
    if float(resolution) <= 0:
        raise ValueError("resolution phải > 0")
    opts = options if isinstance(options, Mapping) else {}
    def number(key: str, default: float) -> float:
        value = opts.get(key, default)
        try:
            value = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{key} phải là số") from exc
        if value < 0:
            raise ValueError(f"{key} phải >= 0")
        return value
    src = np.asarray(classes, dtype=np.uint8).copy()
    out, changed, keep = clear_outside_walls_preserve_regions(
        src,
        float(resolution),
        min_free_area_m2=number("exterior_min_free_m2", 0.10),
        min_occupied_area_m2=number("exterior_min_occupied_m2", 0.02),
        margin_cells=int(number("exterior_margin_cells", 2)),
        return_mask=True,
    )
    interior_changed = int(np.count_nonzero(out[keep] != src[keep]))
    if interior_changed:
        raise RuntimeError(
            f"outside-only đã đổi {interior_changed} ô nội bộ; từ chối kết quả"
        )
    stages = [
        {
            "stage": "exterior",
            "label": "Dọn ngoài tường",
            "changed_cells": int(changed),
            "detail": "chỉ ô ngoài map → UNKNOWN; giữ nguyên nội bộ",
        },
        {
            "stage": "validation",
            "label": "Kiểm tra nội bộ",
            "changed_cells": 0,
            "detail": "PASS — 0 ô trong map bị đổi",
        },
    ]
    warnings: list[str] = []
    tidy_report: dict[str, Any] = {}
    if bool(opts.get("tidy_walls", True)):
        out, tidy_report, warning = _tidy_walls_keep_interior(out, float(resolution), opts)
        if warning:
            warnings.append(warning)
        stages.append({
            "stage": "walls",
            "label": f"Gọn tường (giữ {tidy_report.get('interior_objects', 0)} vật bên trong)",
            "changed_cells": int(tidy_report.get("wall_cells_changed", 0)),
            "detail": warning or "tường gộp/nắn/làm mảnh như làm sạch sâu; vật cản bên trong giữ nguyên từng ô",
        })
    diff = diff_statistics(src, out)
    report = {
        "op": "outside_only",
        "outside_cells": int(changed),
        "tidy_walls": tidy_report,
        "interior_changed_cells": interior_changed,
        "interior_preserved": True,
        "pipeline": {
            "version": 1,
            "single_pass": True,
            "source": "committed_map",
            "mode": "outside_only",
            "stages": stages,
        },
        "pipeline_stages": stages,
        "diff": diff,
        "guardrail": {
            "ok": True,
            "reasons": [],
            "warnings": warnings,
        },
    }
    return CleanResult(classes=out, report=report, accepted=True, reasons=[], diff=diff)


def interior_obstacle_mask(classes: np.ndarray, resolution: float | None = None,
                           wall_merge_m: float = 0.10) -> tuple[np.ndarray, int]:
    """Vật cản BÊN TRONG phòng (+ túi "chưa biết" kín nằm trong chúng): thành phần vật cản không chạm vùng chưa biết NGOÀI phòng.

    "Ngoài phòng" = vùng chưa biết thông ra mép ảnh. Túi chưa biết kín bên trong (lõi bàn, gầm tủ LiDAR không thấy) không tính là ngoài,
    nên bàn/tủ có lõi xám vẫn được nhận là vật bên trong. Tường bao luôn giáp vùng chưa biết bên ngoài.
    """
    c = np.asarray(classes)
    unknown = (c == UNKNOWN).astype(np.uint8)
    n_u, lab_u = cv2.connectedComponents(unknown, connectivity=4)
    border = set(np.unique(np.concatenate([lab_u[0, :], lab_u[-1, :], lab_u[:, 0], lab_u[:, -1]]))) - {0}
    exterior = np.isin(lab_u, list(border)) & (unknown == 1)
    pockets = (unknown == 1) & ~exterior
    occ = (c == OCCUPIED).astype(np.uint8)
    solid = ((occ == 1) | pockets).astype(np.uint8)              # vật + lõi chưa biết của nó là một khối
    n, labels = cv2.connectedComponents(solid, connectivity=8)
    if n <= 1:
        return np.zeros(occ.shape, bool), 0
    near_exterior = cv2.dilate(exterior.astype(np.uint8), np.ones((3, 3), np.uint8),
                               borderType=cv2.BORDER_CONSTANT, borderValue=1).astype(bool)
    touching = np.unique(labels[near_exterior & (solid == 1)])
    wall = (solid == 1) & np.isin(labels, touching)
    interior = (solid == 1) & ~wall
    if resolution and interior.any() and wall.any():
        # Vệt nằm sát tường bao (≤ khoảng gộp tường đôi) là dấu tường lặp do SLAM chồng, không phải đồ vật ⇒ để pipeline gộp.
        dist = cv2.distanceTransform((~wall).astype(np.uint8), cv2.DIST_L2, 5) * float(resolution)
        for lab in set(np.unique(labels[interior])) - {0}:
            comp = labels == lab
            # dist là tâm-tới-tâm ô ⇒ khe thật = dist − 1 ô
            if float(dist[comp].min()) - float(resolution) <= wall_merge_m + 1e-6:
                interior &= ~comp
    count = len(set(np.unique(labels[interior])) - {0})
    return interior, count


def _tidy_walls_keep_interior(classes: np.ndarray, resolution: float,
                              options: Mapping[str, Any]) -> tuple[np.ndarray, dict[str, Any], str]:
    """Gọn tường như "Làm sạch sâu" nhưng trả lại NGUYÊN TRẠNG mọi vật cản bên trong (+ đệm 2 ô quanh chúng).

    Nếu pipeline sâu bị cổng an toàn chặn ⇒ giữ kết quả chỉ dọn ngoài và trả cảnh báo.
    """
    src = np.asarray(classes, dtype=np.uint8)
    merge_m = _num(options.get("merge_double_wall_cm"), 10.0, low=1.0, high=100.0, name="merge_double_wall_cm") / 100.0
    interior, count = interior_obstacle_mask(src, resolution, merge_m)
    deep = run_clean_pipeline(src, resolution, options)
    if not deep.accepted:
        return src.copy(), {"interior_objects": count, "wall_cells_changed": 0}, \
            "Gọn tường bị cổng an toàn chặn — chỉ dọn ngoài map: " + "; ".join(deep.reasons)
    out = np.asarray(deep.classes, dtype=np.uint8).copy()
    keep = cv2.dilate(interior.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    out[keep] = src[keep]
    # Vật bên trong phải còn nguyên từng ô.
    if not np.array_equal(out[interior], src[interior]):          # pragma: no cover — bảo vệ
        return src.copy(), {"interior_objects": count, "wall_cells_changed": 0}, "Gọn tường làm đổi vật bên trong — bỏ"
    changed = int(np.count_nonzero(out != src))
    return out, {"interior_objects": count, "wall_cells_changed": changed,
                 "interior_cells_preserved": int(interior.sum())}, ""
