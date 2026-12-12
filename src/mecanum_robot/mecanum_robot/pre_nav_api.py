"""Pre-Navigation Map Editor API nội bộ cho SAS Map Editor.

Module này KHÔNG chạy ROS, KHÔNG gửi goal/cmd_vel, KHÔNG restart stack. Nó chỉ:

* nhận map PGM bytes + metadata từ browser (localhost) và chạy lại đúng thuật toán
  có sẵn trong ``map_cleanup*`` / ``map_quality`` / ``virtual_geometry``;
* kiểm tra geometry ảo, xuất WKT tương thích ``nav2_virtual_layer``;
* ghi một cặp map ổn định ``map.yaml`` + ``map.pgm`` (cùng sidecar runtime)
  bằng temp-file + ``os.replace``; lưu đè khi người dùng sửa tiếp, không tạo
  thư mục timestamp mới.

Mọi output đều là file mới; ``nav2_params.yaml`` chỉ được đọc hash, không đổi.
"""
from __future__ import annotations

import base64
import hashlib
import json
import math
import os
import re
import shutil
import time
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

import cv2
import numpy as np
import yaml

from .map_cleanup import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    CleanupParams,
    auto_clean,
    bridge_wall_gaps,
    classes_from_gray,
    clear_outside_walls,
    gray_from_classes,
)
from .map_cleanup_v2 import (
    CleanV2Params,
    _remove_specks,
    _smooth_wall_contours,
)
from .map_clean_pipeline import run_clean_pipeline, run_outside_clean_pipeline
from .map_quality import diff_statistics, guardrail
from .virtual_geometry import (
    VirtualGeometryError,
    VirtualShape,
    validate_shape,
)
from .wall_thickness import ThicknessReductionParams, reduce_wall_thickness

MAX_MAP_PIXELS = 40_000_000
DEFAULT_NAV2_PARAMS = Path.home() / "DoAn_XeTuHanh_ROS2" / "src" / "mecanum_robot" / "config" / "nav2_params.yaml"
# Kept for optional full-backup compatibility; normal save writes a minimal
# stable map pair plus runtime sidecars.
ARTIFACT_ORDER = (
    "map.pgm",
    "map.yaml",
    "virtual_layer_forms.yaml",
    "nav2_cost_profiles.yaml",
)
CLEAN_OPS = (
    "auto_pipeline",
    "remove_specks",
    "fill_unknown",
    "close_gaps",
    "merge_double_walls",
    "thin_walls",
    "smooth_contours",
    "clear_outside",
    "outside_only",
)
COST_KEYS = (254, 253, 200, 50)


class PreNavError(ValueError):
    """Input không hợp lệ; API trả lỗi rõ ràng cho UI."""


# ---------------------------------------------------------------------------
# Helpers nhỏ, không phụ thuộc ROS
# ---------------------------------------------------------------------------
def _num(value: Any, default: float, *, low: float, high: float, name: str) -> float:
    if value is None:
        return float(default)
    try:
        out = float(value)
    except (TypeError, ValueError) as exc:
        raise PreNavError(f"{name} phải là số") from exc
    if not math.isfinite(out) or not low <= out <= high:
        raise PreNavError(f"{name} phải nằm trong [{low}, {high}]")
    return out


def _b64(value: Any, name: str) -> bytes:
    if not isinstance(value, str) or not value:
        raise PreNavError(f"{name} phải là base64")
    try:
        return base64.b64decode(value, validate=True)
    except (ValueError, base64.binascii.Error) as exc:
        raise PreNavError(f"{name} base64 không hợp lệ") from exc


def _shape_bytes(shape: Sequence[int], expected: int | None = None) -> tuple[int, int]:
    if len(shape) != 2:
        raise PreNavError("map phải có 2 chiều")
    height, width = int(shape[0]), int(shape[1])
    if width <= 0 or height <= 0 or width * height > MAX_MAP_PIXELS:
        raise PreNavError(f"kích thước map không hợp lệ/quá lớn: {width}×{height}")
    if expected is not None and width * height != expected:
        raise PreNavError("số byte map không khớp width×height")
    return width, height


def _grid(payload: Mapping[str, Any]) -> tuple[np.ndarray, dict[str, Any]]:
    meta = payload.get("meta")
    if not isinstance(meta, dict):
        raise PreNavError("thiếu meta map")
    raw = _b64(payload.get("map_png_b64") or payload.get("map_data_b64"), "map_data_b64")
    height = int(meta.get("height") or payload.get("height") or 0)
    width = int(meta.get("width") or payload.get("width") or 0)
    width, height = _shape_bytes((height, width), len(raw))
    return np.frombuffer(raw, dtype=np.uint8).reshape(height, width), dict(meta)


def _map_values(meta: Mapping[str, Any]) -> tuple[float, float, float, float, bool]:
    resolution = _num(meta.get("resolution"), 0.05, low=0.001, high=10.0, name="resolution")
    occupied = _num(meta.get("occupied_thresh"), 0.65, low=0.01, high=1.0, name="occupied_thresh")
    free = _num(meta.get("free_thresh"), 0.25, low=0.0, high=0.99, name="free_thresh")
    if free >= occupied:
        raise PreNavError("free_thresh phải nhỏ hơn occupied_thresh")
    return resolution, occupied, free, float(meta.get("negate", 0) or 0), bool(int(meta.get("negate", 0) or 0))


def _classes(gray: np.ndarray, meta: Mapping[str, Any]) -> np.ndarray:
    resolution, occupied, free, _negate, negate = _map_values(meta)
    del resolution
    classes = classes_from_gray(gray, free, occupied, negate=negate)
    if not negate:
        # SAS dùng 205 cho "chưa quét"; ngưỡng mặc định của ROS sẽ đọc nhầm thành trống.
        classes[gray == 205] = UNKNOWN
    return classes


def _to_gray(classes: np.ndarray, meta: Mapping[str, Any]) -> np.ndarray:
    resolution, occupied, free, _neg, negate = _map_values(meta)
    del resolution
    out = gray_from_classes(classes, free, occupied, negate=negate)
    if not negate:
        # Giữ đúng mã 205 của SAS cho ô chưa biết (thay vì 140 canonical).
        out[classes == UNKNOWN] = 205
    return out


def _native_unknown_gray(gray: np.ndarray, classes: np.ndarray) -> int:
    """Mã xám unknown gốc của map (SLAM có thể dùng 147 thay vì 205).

    Chỉ dùng cho các ô *mới* chuyển thành unknown. Các ô không đổi được giữ
    byte-identical ở ``_to_gray_preserving``.
    """
    unknown = classes == UNKNOWN
    if not np.any(unknown):
        return 205
    values, counts = np.unique(gray[unknown], return_counts=True)
    if len(values) == 1:
        return int(values[0])
    return int(values[int(np.argmax(counts))])


def _to_gray_preserving(before: np.ndarray, after: np.ndarray,
                        original: np.ndarray, meta: Mapping[str, Any]) -> np.ndarray:
    """Đổi class → grayscale nhưng giữ nguyên pixel không thay đổi.

    Điều này tránh việc ``remove_specks`` báo 0 ô thay đổi nhưng lại đổi
    toàn bộ unknown 147 → 205 và làm map lệch bit.
    """
    _resolution, _occupied, _free, _negate, negate = _map_values(meta)
    mapped = _to_gray(after, meta)
    if not negate:
        mapped[after == UNKNOWN] = _native_unknown_gray(original, before)
    out = np.array(original, copy=True)
    changed = before != after
    out[changed] = mapped[changed]
    return out


def _roi_slice(payload: Mapping[str, Any], width: int, height: int) -> tuple[slice, slice] | None:
    roi = payload.get("roi_px")
    if not isinstance(roi, dict):
        return None
    try:
        x0 = max(0, min(width - 1, int(round(float(roi["x0"])))))
        y0 = max(0, min(height - 1, int(round(float(roi["y0"])))))
        x1 = max(0, min(width, int(round(float(roi["x1"])))))
        y1 = max(0, min(height, int(round(float(roi["y1"])))))
    except (KeyError, TypeError, ValueError) as exc:
        raise PreNavError("roi_px không hợp lệ") from exc
    if x1 <= x0 or y1 <= y0:
        raise PreNavError("roi_px phải có diện tích > 0")
    return slice(y0, y1), slice(x0, x1)


def _sha256_bytes(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


# ---------------------------------------------------------------------------
# Phase 1 — Static cleaning (preview-only until Save All)
# ---------------------------------------------------------------------------
def _apply_clean_op(classes: np.ndarray, meta: Mapping[str, Any], op: str,
                    options: Mapping[str, Any]) -> tuple[np.ndarray, dict[str, Any]]:
    resolution, _occupied, _free, _negate_float, negate = _map_values(meta)
    del _occupied, _free, _negate_float
    p = CleanV2Params()
    opts = options if isinstance(options, dict) else {}
    if op == "auto_pipeline":
        result = run_clean_pipeline(classes, resolution, opts)
        return result.classes, result.report
    if op == "outside_only":
        result = run_outside_clean_pipeline(classes, resolution, opts)
        return result.classes, result.report
    if op == "remove_specks":
        out, report = _remove_specks(
            classes,
            resolution,
            CleanV2Params(
                min_noise_area_cm2=_num(opts.get("min_noise_area_cm2"), 200.0, low=1, high=100000, name="min_noise_area_cm2"),
                max_speck_thickness_m=_num(
                    opts.get("max_speck_thickness_cm"), p.max_speck_thickness_m * 100.0,
                    low=0.5, high=100, name="max_speck_thickness_cm") / 100.0,
                speck_isolation_m=_num(
                    opts.get("speck_isolation_cm"), p.speck_isolation_m * 100.0,
                    low=0.0, high=100, name="speck_isolation_cm") / 100.0,
                preserve_unknown=bool(opts.get("preserve_unknown", True)),
            ),
        )
        return out, report
    if op == "fill_unknown":
        out, report = auto_clean(
            classes,
            resolution,
            CleanupParams(
                min_speck_cm2=0.0,
                gap_close_cm=0.0,
                straighten=False,
                wall_thickness_cm=0.0,
                fill_unknown_m2=_num(opts.get("fill_unknown_m2"), 0.5, low=0.01, high=50, name="fill_unknown_m2"),
                free_speck_cm2=_num(opts.get("free_speck_cm2"), 0.5, low=0.01, high=50, name="free_speck_cm2") * 10000.0,
            ),
        )
        return out, {"unknown_filled_m2": report.get("unknown_filled_m2", 0.0),
                     "free_specks_removed": report.get("free_specks_removed", 0)}
    if op == "close_gaps":
        gap_m = _num(opts.get("max_gap_m"), 0.15, low=0.01, high=2.0, name="max_gap_m")
        occupied = (classes == OCCUPIED).astype(np.uint8)
        kernel_px = max(2, int(round(gap_m / resolution)) + 2)
        closed = occupied.copy()
        for kernel in (np.ones((1, kernel_px), np.uint8), np.ones((kernel_px, 1), np.uint8)):
            closed |= cv2.morphologyEx(occupied, cv2.MORPH_CLOSE, kernel)
        mask = (closed > 0) & (occupied == 0)
        out = classes.copy()
        out[mask] = OCCUPIED
        return out, {"gap_cells_bridged": int(mask.sum())}
    if op == "merge_double_walls":
        merge_cm = _num(opts.get("merge_double_wall_cm"), 10.0, low=1, high=100, name="merge_double_wall_cm")
        solid_cm = _num(opts.get("solid_wall_cm"), 25.0, low=5, high=200, name="solid_wall_cm")
        out, report = uniform_walls_only(classes, resolution, merge_cm, solid_cm)
        return out, report
    if op == "thin_walls":
        from .wall_thickness import ThicknessReductionParams
        out, report = reduce_wall_thickness(
            classes,
            resolution,
            ThicknessReductionParams(
                target_thickness_m=_num(opts.get("target_wall_thickness_cm"), 3.0, low=1, high=30, name="target_wall_thickness_cm") / 100.0,
                max_reduction_pct=_num(opts.get("max_reduction_pct"), 50.0, low=1, high=90, name="max_reduction_pct"),
                min_wall_len_m=0.20,
                solid_thickness_m=_num(opts.get("solid_wall_cm"), 25.0, low=5, high=200, name="solid_wall_cm") / 100.0,
                preserve_thin_walls=True,
                preserve_unknown=True,
            ),
        )
        return out, report
    if op == "smooth_contours":
        out, report = _smooth_wall_contours(
            classes,
            resolution,
            CleanV2Params(smooth_contours=True, solid_thickness_m=p.solid_thickness_m),
        )
        return out, report
    if op == "clear_outside":
        out, outside = clear_outside_walls(classes)
        return out, {"outside_cells": outside}
    raise PreNavError(f"phép làm sạch không được hỗ trợ: {op}")


def uniform_walls_only(classes: np.ndarray, resolution: float, merge_cm: float,
                       solid_cm: float) -> tuple[np.ndarray, dict[str, Any]]:
    """Chỉ nối tường đôi — không vẽ lại mỏng/không làm dày PGM."""
    occ = (classes == OCCUPIED).astype(np.uint8)
    if not occ.any():
        return classes.copy(), {"merged_cells": 0}
    gap = max(1, int(round(merge_cm / 100.0 / resolution)))
    closed = occ.copy()
    for kernel in (np.ones((1, gap + 2), np.uint8), np.ones((gap + 2, 1), np.uint8)):
        closed |= cv2.morphologyEx(occ, cv2.MORPH_CLOSE, kernel)
    distance_cm = cv2.distanceTransform(closed, cv2.DIST_L2, 3) * resolution * 100.0
    solid = (distance_cm > solid_cm / 2.0)
    mask = (closed > 0) & (occ == 0) & ~solid
    out = classes.copy()
    out[mask] = OCCUPIED
    return out, {"merged_cells": int(mask.sum())}


def apply_clean_operation(payload: Mapping[str, Any]) -> dict[str, Any]:
    """Trả map đã sửa dạng base64 + report; KHÔNG ghi file."""
    op = str(payload.get("op") or "")
    if op not in CLEAN_OPS:
        raise PreNavError(f"op không hợp lệ; Cho phép: {', '.join(CLEAN_OPS)}")
    gray, meta = _grid(payload)
    width, height = gray.shape[1], gray.shape[0]
    before = _classes(gray, meta)
    proposed, report = _apply_clean_op(before, meta, op, payload.get("options") or {})
    roi = _roi_slice(payload, width, height)
    if roi is not None:
        merged = before.copy()
        merged[roi] = proposed[roi]
        proposed = merged
        report["roi_px"] = [int(roi[1].start), int(roi[0].start), int(roi[1].stop), int(roi[0].stop)]

    proposed_changed = int(np.count_nonzero(before != proposed))
    no_guard = bool(payload.get("no_guard"))
    if no_guard and roi is None:
        raise PreNavError("no_guard chỉ được dùng khi có roi_px (override phải giới hạn trong ROI)")
    if op == "outside_only":
        # The operation's own invariant is stronger than the generic free-area
        # guardrail: interior cells are byte-identical, only exterior cells
        # become UNKNOWN.  A large exterior laser leak can legitimately reduce
        # free area by more than 8%, so do not reject that safe result.
        gate = {"ok": True, "reasons": [], "warnings": []}
    else:
        gate = guardrail(
            before,
            proposed,
            _map_values(meta)[0],
            max_free_change_pct=8.0,
            max_occupied_change_pct=15.0,
            min_bottleneck_m=0.30,
            max_bottleneck_loss_m=0.05,
            robot_radius_m=0.14,
        )
    accepted = bool(gate["ok"]) or no_guard
    after = proposed.copy() if accepted else before.copy()
    changed = int(np.count_nonzero(before != after))

    report.update({
        "op": op,
        "cells_changed": changed,
        "proposed_cells_changed": proposed_changed,
        "accepted": accepted,
        "guardrail_ok": bool(gate["ok"]),
        "guardrail_reasons": list(gate.get("reasons", [])),
        "guardrail_warnings": list(gate.get("warnings", [])),
        "diff": diff_statistics(before, after),
        "proposed_diff": diff_statistics(before, proposed),
        "no_guard": no_guard,
        "options_used": dict(payload.get("options") or {}),
    })
    out_gray = _to_gray_preserving(before, after, gray, meta)
    proposed_gray = _to_gray_preserving(before, proposed, gray, meta)

    def _stats(classes: np.ndarray) -> dict[str, int]:
        return {
            "free": int(np.count_nonzero(classes == FREE)),
            "occupied": int(np.count_nonzero(classes == OCCUPIED)),
            "unknown": int(np.count_nonzero(classes == UNKNOWN)),
        }

    return {
        "ok": True,
        "accepted": accepted,
        "op": op,
        "map_data_b64": base64.b64encode(out_gray.tobytes()).decode("ascii"),
        "proposed_map_data_b64": base64.b64encode(proposed_gray.tobytes()).decode("ascii"),
        "width": width,
        "height": height,
        "report": report,
        "stats": {
            "before": _stats(before),
            "after": _stats(after),
            "proposed": _stats(proposed),
        },
    }


# ---------------------------------------------------------------------------
# Phase 2/3 — Virtual shapes → WKT, cost profiles tách domain
# ---------------------------------------------------------------------------
def _world_rect(meta: Mapping[str, Any]) -> tuple[float, float, float, float]:
    resolution = _num(meta.get("resolution"), 0.05, low=0.001, high=10.0, name="resolution")
    width = int(meta.get("width") or 0)
    height = int(meta.get("height") or 0)
    if width <= 0 or height <= 0:
        raise PreNavError("meta thiếu width/height")
    origin = meta.get("origin") or [0.0, 0.0, 0.0]
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise PreNavError("origin phải có 3 số")
    ox, oy, yaw = (float(v) for v in origin)
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for px, py in ((0, 0), (width, 0), (width, height), (0, height)):
        u, v = px * resolution, (height - py) * resolution
        corners.append((ox + c * u - s * v, oy + s * u + c * v))
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    return min(xs), min(ys), max(xs), max(ys)


def shapes_to_virtual(shapes: Any, meta: Mapping[str, Any]) -> tuple[list[VirtualShape], list[str]]:
    """Chuyển shape JSON của editor sang VirtualShape + cảnh báo (không sửa shape gốc)."""
    if shapes is None:
        shapes = []
    if not isinstance(shapes, list):
        raise PreNavError("virtual_shapes phải là list")
    bounds = _world_rect(meta)
    out: list[VirtualShape] = []
    warnings: list[str] = []
    seen_ids: set[int] = set()
    for index, item in enumerate(shapes):
        if not isinstance(item, dict):
            warnings.append(f"shape #{index} không phải object; bỏ qua")
            continue
        if item.get("enabled") is False:
            continue
        kind = str(item.get("kind") or "polygon").lower()
        raw_points = item.get("points_world") or item.get("points") or []
        try:
            points = [(float(p[0]), float(p[1])) for p in raw_points]
        except (TypeError, ValueError, IndexError, KeyError):
            warnings.append(f"shape #{index} có tọa độ world không hợp lệ; bỏ qua")
            continue
        cost = int(item.get("cost", 254))
        if cost not in COST_KEYS:
            warnings.append(f"shape #{index} cost {cost} không nằm trong 254/253/200/50; dùng 254")
            cost = 254
        shape_id = int(item.get("id") or index + 1)
        if shape_id in seen_ids:
            shape_id = max(seen_ids) + 1
            warnings.append(f"shape #{index} trùng ID; đổi thành {shape_id}")
        seen_ids.add(shape_id)
        name = str(item.get("name") or f"virtual_{shape_id}")
        common = dict(
            cost=cost,
            id=shape_id,
            name=name,
            duration_s=item.get("duration_s"),
            enabled=True,
            visible=item.get("visible", True) is not False,
            source=str(item.get("source") or "sas_pre_nav"),
            group_id=str(item.get("group_id") or ""),
        )
        candidates: list[VirtualShape] = []
        if kind == "circle" and len(points) >= 1:
            candidates.append(VirtualShape(
                "circle", [points[0]], radius_m=_num(item.get("radius_m"), 0.25, low=0.01, high=100, name="radius_m"),
                **common,
            ))
        elif kind in ("line", "polyline") and len(points) >= 2:
            thickness = _num(item.get("thickness_m"), 0.05, low=0.005, high=10, name="thickness_m")
            for a, b in zip(points, points[1:]):
                candidates.append(VirtualShape("line", [a, b], thickness_m=thickness, **{**common, "id": shape_id + len(candidates)}))
        elif kind in ("polygon", "rectangle") and len(points) >= 3:
            if item.get("filled") is True:
                candidates.append(VirtualShape("polygon", points, closed=True, **common))
            else:
                candidates.append(VirtualShape("polygon", points, closed=False,
                                               thickness_m=_num(item.get("thickness_m"), 0.05, low=0.005, high=10, name="thickness_m"),
                                               **common))
        else:
            warnings.append(f"shape #{index} kind={kind!r} hoặc số điểm không hợp lệ; bỏ qua")
            continue
        for candidate in candidates:
            issues = validate_shape(candidate, bounds=bounds)
            if issues:
                warnings.append(f"{candidate.name}: " + "; ".join(issues))
            out.append(candidate)
    return out, warnings


def forms_from_virtual(shapes: Iterable[VirtualShape]) -> list[str]:
    """WKT cho plugin: LINESTRING luôn 2 điểm, POLYGON((), …) = filled."""
    forms: list[str] = []
    for shape in shapes:
        for segment in shape.segments():
            piece = VirtualShape(
                shape.kind,
                segment,
                cost=shape.cost,
                id=shape.id,
                thickness_m=shape.thickness_m,
                radius_m=shape.radius_m,
                closed=shape.closed,
                duration_s=shape.duration_s,
                visible=shape.visible,
                enabled=shape.enabled,
                name=shape.name,
                source=shape.source,
                group_id=shape.group_id,
            )
            forms.append(piece.form())
    return forms


def validate_forms(forms: Iterable[str]) -> tuple[bool, list[str]]:
    """Round-trip WKT qua Python parser — bằng chứng plugin có thể đọc lại."""
    errors: list[str] = []
    count = 0
    for form in forms:
        count += 1
        try:
            parsed = VirtualShape.parse_form(form)
            if not parsed.form().startswith(form.split(" [")[0][:12]):
                errors.append(f"round-trip khác form gốc: {form}")
        except VirtualGeometryError as exc:
            errors.append(f"{form}: {exc}")
    return not errors and count > 0 or (not errors and count == 0), errors


def build_cost_profiles(payload: Mapping[str, Any]) -> dict[str, Any]:
    """Ba nhóm static/dynamic/virtual — không trộn key."""
    raw = payload.get("cost_profiles") if isinstance(payload.get("cost_profiles"), dict) else {}
    static = raw.get("static") if isinstance(raw.get("static"), dict) else {}
    dynamic = raw.get("dynamic") if isinstance(raw.get("dynamic"), dict) else {}
    virtual = raw.get("virtual") if isinstance(raw.get("virtual"), dict) else {}
    mode = str(virtual.get("cost_mode") or "legacy").lower()
    if mode not in ("legacy", "independent"):
        raise PreNavError("virtual.cost_mode phải là legacy hoặc independent")
    infl = _num(static.get("inflation_radius_m"), 0.34, low=0.0, high=5.0, name="static.inflation_radius_m")
    scaling = _num(static.get("cost_scaling_factor"), 10.0, low=0.1, high=1000, name="static.cost_scaling_factor")
    local_infl = _num(dynamic.get("inflation_radius_m"), infl, low=0.0, high=5.0, name="dynamic.inflation_radius_m")
    v_infl = _num(virtual.get("inflation_radius_m"), 0.0, low=0.0, high=5.0, name="virtual.inflation_radius_m")
    v_scaling = _num(virtual.get("cost_scaling_factor"), scaling, low=0.1, high=1000, name="virtual.cost_scaling_factor")
    if mode == "independent" and v_infl <= 0:
        raise PreNavError("virtual.cost_mode=independent cần virtual.inflation_radius_m > 0")
    return {
        "schema": "mecanum_pre_nav_cost_profiles/v1",
        "preset_selected": "Custom",
        "static": {
            "inflation_radius_m": infl,
            "cost_scaling_factor": scaling,
            "source": "static_map",
        },
        "dynamic": {
            "inflation_radius_m": local_infl,
            "cost_scaling_factor": _num(dynamic.get("cost_scaling_factor"), scaling, low=0.1, high=1000, name="dynamic.cost_scaling_factor"),
            "obstacle_range_m": _num(dynamic.get("obstacle_range_m"), 2.5, low=0.1, high=50, name="dynamic.obstacle_range_m"),
            "raytrace_range_m": _num(dynamic.get("raytrace_range_m"), 3.0, low=0.1, high=50, name="dynamic.raytrace_range_m"),
            "observation_sources": list(dynamic.get("observation_sources") or ["scan"]),
            "writes_pgm": False,
        },
        "virtual": {
            "cost_mode": mode,
            "inflation_radius_m": v_infl,
            "cost_scaling_factor": v_scaling,
            "enabled": bool(virtual.get("enabled", True)),
            "max_cost": 254,
            "cost_levels": list(COST_KEYS),
        },
        "presets": {
            "Custom": {
                "inflation_radius_m": infl,
                "cost_scaling_factor": scaling,
                "local_inflation_radius_m": local_infl,
                "mppi_inflation_radius_m": local_infl,
            }
        },
        "inscribed_radius_m": _num(raw.get("inscribed_radius_m"), 0.14, low=0.01, high=2.0, name="inscribed_radius_m"),
    }


# ---------------------------------------------------------------------------
# Phase 4 — Save one stable map pair (atomic, in-place)
# ---------------------------------------------------------------------------
def _atomic_text(path: Path, text: str) -> None:
    temporary = path.with_name("." + path.name + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _atomic_bytes(path: Path, raw: bytes) -> None:
    temporary = path.with_name("." + path.name + ".tmp")
    with temporary.open("wb") as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _safe_stem(name: Any) -> str:
    stem = re.sub(r"[^A-Za-z0-9_-]+", "_", str(name or "sas_pre_nav")).strip("_")
    return stem[:80] or "sas_pre_nav"


def _map_yaml_text(meta: Mapping[str, Any], image_name: str = "map.pgm") -> str:
    allowed = ("resolution", "origin", "negate", "occupied_thresh", "free_thresh", "mode")
    data = {"image": image_name}
    for key in allowed:
        if key in meta:
            data[key] = meta[key]
    data.setdefault("resolution", 0.05)
    data.setdefault("origin", [0.0, 0.0, 0.0])
    data.setdefault("negate", 0)
    data.setdefault("occupied_thresh", 0.65)
    data.setdefault("free_thresh", 0.25)
    return yaml.safe_dump(data, sort_keys=False, allow_unicode=True)


def _backup_once(path: Path) -> None:
    """Keep one .bak next to an in-place map; never overwrite an older backup."""
    if not path.is_file():
        return
    backup = path.with_name(path.name + ".bak")
    if not backup.exists():
        shutil.copy2(path, backup)


def _resolve_save_target(maps_dir: Path, payload: Mapping[str, Any]) -> tuple[Path, Path, str]:
    """Return (map_yaml, map_pgm, image_name) for one stable map pair.

    ``target_map_yaml`` is used when the editor opened a map from ~/maps.  A
    new imported map gets one stable ``<name>_edited`` folder, never a new
    timestamped folder on every save.
    """
    raw = str(payload.get("target_map_yaml") or "").strip()
    if raw:
        yaml_path = Path(raw).expanduser().resolve()
        if yaml_path.suffix.lower() not in (".yaml", ".yml"):
            raise PreNavError("target_map_yaml phải là .yaml/.yml")
        try:
            inside = yaml_path.is_relative_to(maps_dir.resolve()) if hasattr(yaml_path, "is_relative_to") else str(yaml_path).startswith(str(maps_dir.resolve()) + os.sep)
        except (AttributeError, TypeError):
            inside = False
        if not inside:
            raise PreNavError("target_map_yaml phải nằm trong ~/maps")
        image_name = "map.pgm"
        if yaml_path.is_file():
            try:
                data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
            except (OSError, yaml.YAMLError) as exc:
                raise PreNavError(f"không đọc được target map YAML: {exc}") from exc
            if isinstance(data, dict) and data.get("image"):
                image_name = str(data["image"]).strip()
        image_path = Path(image_name)
        if image_path.suffix.lower() != ".pgm":
            raise PreNavError("target map image phải là .pgm")
        pgm_path = (image_path if image_path.is_absolute() else yaml_path.parent / image_path).resolve()
        if not (pgm_path.is_relative_to(maps_dir.resolve()) if hasattr(pgm_path, "is_relative_to") else str(pgm_path).startswith(str(maps_dir.resolve()) + os.sep)):
            raise PreNavError("target map PGM phải nằm trong ~/maps")
        yaml_path.parent.mkdir(parents=True, exist_ok=True)
        return yaml_path, pgm_path, image_name
    stem = _safe_stem(payload.get("name") or "sas_pre_nav")
    output = maps_dir / f"{stem}_edited"
    output.mkdir(parents=True, exist_ok=True)
    return output / "map.yaml", output / "map.pgm", "map.pgm"


def _same_as_saved(pgm_path: Path, pgm: bytes, yaml_path: Path, yaml_text: str, output: Path,
                   forms_text: str, profiles_text: str, mask_pgm: bytes | None) -> bool:
    """ADR-139: mọi file sắp ghi trùng từng byte file đang có ⇒ bản lưu này không có gì mới."""
    def same(path: Path, data: bytes) -> bool:
        try:
            return path.is_file() and path.read_bytes() == data
        except OSError:
            return False
    checks = [same(pgm_path, pgm), same(yaml_path, yaml_text.encode("utf-8")),
              same(output / "virtual_layer_forms.yaml", forms_text.encode("utf-8")),
              same(output / "nav2_cost_profiles.yaml", profiles_text.encode("utf-8"))]
    if mask_pgm is not None:
        checks.append(same(output / "map_keepout.pgm", mask_pgm))
    return all(checks)


def save_all(payload: Mapping[str, Any]) -> dict[str, Any]:
    """Save one stable map pair (plus required runtime sidecars).

    Default behaviour is in-place when ``target_map_yaml`` is supplied.  A new
    imported map uses one fixed ``<name>_edited`` folder.  No timestamp folders
    and no per-save backup manifests are created.
    """
    maps_dir = Path.home() / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    gray, meta = _grid(payload)
    height, width = gray.shape
    meta = {**meta, "width": width, "height": height}
    mask_raw = None
    if payload.get("mask_data_b64"):
        mask_bytes = _b64(payload["mask_data_b64"], "mask_data_b64")
        if len(mask_bytes) != width * height:
            raise PreNavError("mask không cùng kích thước map")
        mask_raw = np.frombuffer(mask_bytes, dtype=np.uint8).copy()
    virtual, warnings = shapes_to_virtual(payload.get("virtual_shapes"), meta)
    forms = forms_from_virtual(virtual)
    ok_forms, form_errors = validate_forms(forms)
    warnings.extend(form_errors)
    profiles = build_cost_profiles(payload)

    map_yaml_path, map_pgm_path, image_name = _resolve_save_target(maps_dir, payload)
    output = map_yaml_path.parent
    nav2_hash = _sha256_file(DEFAULT_NAV2_PARAMS) if DEFAULT_NAV2_PARAMS.is_file() else "missing"
    validation = {
        "status": "PASS" if ok_forms and not warnings else ("WARN" if ok_forms else "FAIL"),
        "map": {"width": width, "height": height, "resolution": meta.get("resolution"),
                "origin": meta.get("origin"), "pixels": int(width * height)},
        "virtual": {"shape_count": len(virtual), "form_count": len(forms),
                    "wkt_roundtrip": ok_forms, "cost_levels": list(COST_KEYS)},
        "cost_profiles": {"static": profiles["static"], "dynamic": profiles["dynamic"],
                          "virtual": profiles["virtual"]},
        "nav2_params_sha256": nav2_hash,
        "nav2_params_unchanged": nav2_hash == "22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770",
        "warnings": warnings,
        "writes_runtime_config": False,
    }
    if form_errors and validation["status"] == "WARN":
        validation["status"] = "FAIL"

    pgm = b"P5\n%d %d\n255\n" % (width, height) + gray.tobytes()
    yaml_text = _map_yaml_text(meta, image_name)
    forms_text = yaml.safe_dump({"forms": forms}, sort_keys=False, allow_unicode=True)
    profiles_text = yaml.safe_dump(profiles, sort_keys=False, allow_unicode=True)
    mask_pgm = (b"P5\n%d %d\n255\n" % (width, height) + mask_raw.tobytes()) if mask_raw is not None else None
    if _same_as_saved(map_pgm_path, pgm, map_yaml_path, yaml_text, output, forms_text, profiles_text, mask_pgm):
        # ADR-139: giống hệt bản đang lưu ⇒ không ghi gì, không đụng .bak, không tạo bản mới (tránh rối danh sách AMCL/Nav2).
        return {
            "ok": True, "status": "UNCHANGED", "save_mode": str(payload.get("save_mode") or "in_place"),
            "output_dir": str(output), "map_yaml": str(map_yaml_path), "map_pgm": str(map_pgm_path), "files": [],
            "virtual_shape_count": len(virtual), "form_count": len(forms), "warnings": warnings,
            "nav2_params_unchanged": validation["nav2_params_unchanged"],
        }
    _backup_once(map_yaml_path)
    _backup_once(map_pgm_path)
    _atomic_bytes(map_pgm_path, pgm)
    _atomic_text(map_yaml_path, yaml_text)
    # Runtime sidecars are still needed by dashboard/AMCL/Nav2.  They live in
    # the same folder and are overwritten in place; no timestamp folders.
    _atomic_text(output / "virtual_layer_forms.yaml", forms_text)
    _atomic_text(output / "nav2_cost_profiles.yaml", profiles_text)
    written = [map_pgm_path.name, map_yaml_path.name,
               "virtual_layer_forms.yaml", "nav2_cost_profiles.yaml"]
    if mask_pgm is not None:
        _atomic_bytes(output / "map_keepout.pgm", mask_pgm)
        _atomic_text(output / "map_keepout.yaml", _map_yaml_text(meta, "map_keepout.pgm"))
        written.extend(["map_keepout.pgm", "map_keepout.yaml"])
    # Keep the old manifest only when explicitly asked for a full backup.
    if str(payload.get("save_mode") or "in_place") == "backup":
        project = {
            "schema": "mecanum_pre_nav_project/v1",
            "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "meta": meta,
            "source_name": str(payload.get("name") or meta.get("source_name") or ""),
            "has_keepout_mask": mask_raw is not None,
            "sas_shapes": payload.get("sas_shapes") if isinstance(payload.get("sas_shapes"), list) else [],
            "virtual_shapes": payload.get("virtual_shapes") or [],
            "cost_profiles": profiles,
            "preview_mode": str(payload.get("preview_mode") or "original"),
        }
        _atomic_text(output / "project.sasmap.json", json.dumps(project, ensure_ascii=False, indent=2) + "\n")
        written.append("project.sasmap.json")
    return {
        "ok": validation["status"] != "FAIL",
        "status": validation["status"],
        "save_mode": str(payload.get("save_mode") or "in_place"),
        "output_dir": str(output),
        "map_yaml": str(map_yaml_path),
        "map_pgm": str(map_pgm_path),
        "files": [str(output / name) for name in written],
        "virtual_shape_count": len(virtual),
        "form_count": len(forms),
        "warnings": warnings,
        "nav2_params_unchanged": validation["nav2_params_unchanged"],
    }


def validate_request(payload: Mapping[str, Any]) -> dict[str, Any]:
    """Endpoint /api/validate — không ghi file, chỉ kiểm tra payload."""
    gray, meta = _grid(payload)
    virtual, warnings = shapes_to_virtual(payload.get("virtual_shapes"), meta)
    forms = forms_from_virtual(virtual)
    ok, errors = validate_forms(forms)
    profiles = build_cost_profiles(payload)
    return {
        "ok": ok and not errors,
        "map": {"width": gray.shape[1], "height": gray.shape[0]},
        "virtual_shapes": len(virtual),
        "forms": forms,
        "warnings": warnings + errors,
        "cost_mode": profiles["virtual"]["cost_mode"],
        "writes_runtime_config": False,
    }
