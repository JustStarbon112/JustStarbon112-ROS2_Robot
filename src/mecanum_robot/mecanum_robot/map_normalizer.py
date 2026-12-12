"""Tạo bản đồ Nav2 resolution cao hơn từ map SLAM, có preview trước khi ghi."""

from __future__ import annotations

import hashlib
import math
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np
import yaml

NORMALIZATION_SCALE = 4
MAX_NORMALIZED_PIXELS = 2_000_000
MIN_NORMALIZED_RESOLUTION_M = 0.01


@dataclass(frozen=True)
class WorkingNormalizeParams:
    """Chuẩn hoá 2D trên working map — KHÁC Clean: gọn/mảnh/liên tục, có guardrail."""

    min_speck_cm2: float = 60.0
    gap_close_cm: float = 12.0
    straighten: bool = True
    angle_tol_deg: float = 5.0
    wall_thickness_cm: float = 5.0
    fill_unknown_m2: float = 0.25
    free_speck_cm2: float = 2500.0
    # Bổ sung cho pipeline Normalize riêng:
    target_thickness_cm: float = 3.0
    max_reduction_pct: float = 45.0
    solid_thickness_cm: float = 25.0
    contour_epsilon_m: float = 0.02
    contour_dilate_m: float = 0.008
    snap_deg: float = 0.0            # ADR-082: chỉ làm thẳng bậc thang, KHÔNG ép hướng
    min_thickness_cells: int = 2     # ADR-082: target 3 cm nhưng không mỏng hơn 2 ô
    source_slam_yaml: str = ""       # ADR-082: map gốc dùng làm chuẩn vật cản
    max_area_reduction_pct: float = 45.0
    max_free_change_pct: float = 12.0
    max_occupied_increase_pct: float = 8.0
    max_bottleneck_loss_m: float = 0.03
    min_bottleneck_m: float = 0.25
    robot_radius_m: float = 0.14
    vectorize_contours: bool = True


@dataclass
class WorkingNormalizeResult:
    classes: np.ndarray
    before: np.ndarray
    changed_cells: int
    report: dict[str, Any]
    accepted: bool = True
    reasons: list[str] | None = None


def working_map_signature(classes: np.ndarray, params: WorkingNormalizeParams) -> str:
    """Hash của input + bộ thông số; dùng để bỏ qua đúng khi không có gì đổi."""
    data = np.ascontiguousarray(classes, dtype=np.uint8).tobytes()
    return hashlib.md5(data + repr(params).encode("utf-8")).hexdigest()[:16]


def find_source_slam_map(yaml_path: str | Path) -> tuple[Path | None, str]:
    """Tìm map SLAM gốc của một bản `*_normalized_4x.yaml` (ADR-082).

    Ưu tiên metadata `mecanum_normalization.source` do chính `preview_normalize_saved_map`
    ghi; fallback suy từ tên. Trả `(path|None, lý do)` — KHÔNG ghi file.
    """
    path = Path(yaml_path).expanduser().resolve()
    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as exc:
        return None, f"Không đọc được YAML: {exc}"
    meta = config.get("mecanum_normalization")
    if isinstance(meta, dict):
        raw = str(meta.get("source") or "").strip()
        if raw:
            candidate = Path(raw).expanduser()
            if not candidate.is_absolute():
                candidate = path.parent / candidate
            candidate = candidate.resolve()
            if candidate.is_file() and candidate != path:
                return candidate, f"metadata mecanum_normalization.source ({candidate.name})"
    stem = path.stem
    for suffix in ("_normalized_4x", "_normalized"):
        if stem.endswith(suffix):
            candidate = path.with_name(stem[: -len(suffix)] + ".yaml").resolve()
            if candidate.is_file() and candidate != path:
                return candidate, f"suy từ tên {path.name}"
            break
    return None, "không tìm thấy map SLAM gốc (map độc lập hoặc bản nháp)"


def source_classes_on_grid(
    source_yaml: str | Path,
    target_shape: tuple[int, int],
    target_resolution: float,
    target_origin: Sequence[float] = (0.0, 0.0, 0.0),
) -> tuple[np.ndarray, dict[str, Any]]:
    """Đọc map SLAM gốc rồi lấy mask ô theo grid đang mở (ADR-082).

    Dùng nearest-neighbor theo tọa độ world (origin/resolution) nên đúng cả khi
    bản working là supersampling 4× lẫn map có origin khác.
    """
    path = Path(source_yaml).expanduser().resolve()
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    image = Path(str(config["image"]))
    if not image.is_absolute():
        image = path.parent / image
    gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.size == 0:
        raise ValueError(f"Không đọc được ảnh occupancy của map gốc: {image}")
    src_h, src_w = gray.shape
    probability = gray.astype(np.float32) / 255.0
    negate = bool(int(config.get("negate", 0)))
    if not negate:
        probability = 1.0 - probability
    classes = np.ones((src_h, src_w), dtype=np.uint8)
    classes[probability <= float(config.get("free_thresh", 0.25))] = 0
    classes[probability >= float(config.get("occupied_thresh", 0.65))] = 2

    src_res = float(config.get("resolution", 0.05))
    if src_res <= 0 or target_resolution <= 0:
        raise ValueError("Resolution map gốc/working phải > 0")
    src_origin = config.get("origin", [0.0, 0.0, 0.0]) or [0.0, 0.0, 0.0]
    sx, sy = float(src_origin[0]), float(src_origin[1])
    tx, ty = float(target_origin[0]), float(target_origin[1])
    tgt_h, tgt_w = int(target_shape[0]), int(target_shape[1])

    cols = np.arange(tgt_w, dtype=np.float64)
    rows = np.arange(tgt_h, dtype=np.float64)
    world_x = tx + (cols + 0.5) * target_resolution
    world_y = ty + (tgt_h - rows - 0.5) * target_resolution
    s_col = np.floor((world_x - sx) / src_res).astype(np.int64)
    s_row = np.floor((sy + src_h * src_res - world_y) / src_res).astype(np.int64)
    s_col = np.clip(s_col, 0, src_w - 1)
    s_row = np.clip(s_row, 0, src_h - 1)
    sampled = classes[s_row[:, None], s_col[None, :]].astype(np.uint8)
    info = {
        "source_yaml": str(path),
        "source_image": str(image.resolve()),
        "source_shape": [src_h, src_w],
        "source_resolution_m": src_res,
        "target_shape": [tgt_h, tgt_w],
        "target_resolution_m": float(target_resolution),
        "method": "world-coordinate nearest-neighbor",
    }
    return sampled, info


def classify_reference_obstacles(
    reference_mask: np.ndarray, resolution: float, solid_thickness_m: float = 0.25
) -> tuple[np.ndarray, np.ndarray]:
    """Tách vật cản tĩnh (compact) khỏi tường (dài/mảnh) trong map gốc.

    Trả `(protected_mask, wall_like_mask)`. `protected_mask` được khôi phục
    byte-for-byte; `wall_like_mask` mới được phép làm thẳng/làm mỏng.
    """
    mask = np.asarray(reference_mask, dtype=np.uint8)
    protected = np.zeros(mask.shape, dtype=bool)
    wall_like = np.zeros(mask.shape, dtype=bool)
    if not mask.any():
        return protected, wall_like
    res = max(float(resolution), 1e-6)
    solid_px = solid_thickness_m / res
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    for label in range(1, n):
        component = labels == label
        w_px = float(stats[label, cv2.CC_STAT_WIDTH])
        h_px = float(stats[label, cv2.CC_STAT_HEIGHT])
        aspect = max(w_px, h_px) / max(1.0, min(w_px, h_px))
        thickness = 2.0 * float(dist[component].max()) if component.any() else 0.0
        longest_m = max(w_px, h_px) * res
        is_wall = thickness <= solid_px and aspect >= 3.0 and longest_m >= 0.40
        if is_wall:
            wall_like |= component
        else:
            protected |= component
    return protected, wall_like


def clear_outside_observed(
    classes: np.ndarray, protected_mask: np.ndarray | None = None, margin_cells: int = 2
) -> tuple[np.ndarray, int]:
    """Đưa ô đã quan sát nằm xa thân map chính về CHƯA BIẾT (ADR-082).

    Khác `clear_outside_walls()` ở chỗ dùng `FREE ∪ OCCUPIED` thay vì component
    FREE lớn nhất ⇒ không xóa vật cản tách rời bên trong phòng.
    """
    out = np.asarray(classes, dtype=np.uint8).copy()
    observed = (out != 1).astype(np.uint8)
    if not observed.any():
        return out, 0
    protected = (np.zeros(out.shape, dtype=bool) if protected_mask is None
                 else np.asarray(protected_mask, dtype=bool))
    margin = max(1, int(margin_cells))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * margin + 1, 2 * margin + 1))
    core = cv2.erode(observed, kernel).astype(np.uint8)
    if not core.any():
        core = observed
    n, labels, stats, _ = cv2.connectedComponentsWithStats(core, connectivity=8)
    main = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    inverse = np.where(labels == main, 0, 255).astype(np.uint8)
    distance = cv2.distanceTransform(inverse, cv2.DIST_L2, 5)
    outside = observed.astype(bool) & (distance > margin + 1) & ~protected
    changed = int(np.count_nonzero(outside & (out != 1)))
    out[outside] = 1
    return out, changed


def _snap_edges(polygon: np.ndarray, snap_deg: float, min_len_px: float) -> np.ndarray:
    """Snap đoạn đủ dài về hướng 0/45/90/135° nếu lệch trong dung sai."""
    out = polygon.astype(np.float32).copy()
    for i in range(len(out)):
        a = out[i]
        b = out[(i + 1) % len(out)]
        dx, dy = float(b[0] - a[0]), float(b[1] - a[1])
        length = math.hypot(dx, dy)
        if length < min_len_px or length < 1e-6:
            continue
        angle = math.degrees(math.atan2(dy, dx)) % 180.0
        targets = (0.0, 45.0, 90.0, 135.0)
        target = min(targets, key=lambda t: min(abs(angle - t), 180.0 - abs(angle - t)))
        diff = min(abs(angle - target), 180.0 - abs(angle - target))
        if diff <= snap_deg:
            rad = math.radians(target)
            out[(i + 1) % len(out)] = (
                a[0] + length * math.cos(rad), a[1] + length * math.sin(rad))
    return np.rint(out).astype(np.int32)


def _regularize_wall_contours(classes: np.ndarray, resolution: float,
                              p: WorkingNormalizeParams,
                              protected_mask: np.ndarray | None = None,
                              regularize_mask: np.ndarray | None = None) -> tuple[np.ndarray, dict[str, Any]]:
    """Douglas-Peucker CHO TỪNG component tường — không đụng vật cản bảo vệ (ADR-082).

    `regularize_mask` (nếu có) giới hạn phép nắn cho đúng vùng tường của map SLAM gốc.
    `snap_deg <= 0` ⇒ giữ nguyên hướng thật của đoạn thẳng, chỉ gom bậc thang.
    """
    import cv2

    src = np.asarray(classes, dtype=np.uint8)
    out = src.copy()
    occ = (src == 2).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    if count <= 1:
        return out, {"walls_regularized": 0, "segments": 0, "epsilon_px": 0.0}
    res = max(float(resolution), 1e-6)
    epsilon_px = float(np.clip(p.contour_epsilon_m / res, 0.6, 2.0))
    min_len = max(4.0, 0.15 / res)
    solid_px = p.solid_thickness_cm / 100.0 / res
    protected = (np.zeros(src.shape, dtype=bool) if protected_mask is None
                 else np.asarray(protected_mask, dtype=bool))
    allowed = (None if regularize_mask is None
               else np.asarray(regularize_mask, dtype=bool))
    walls = 0
    segments = 0
    for label in range(1, count):
        mask = (labels == label).astype(np.uint8)
        area_px = int(stats[label, cv2.CC_STAT_AREA])
        if area_px < 4:
            continue
        component = mask.astype(bool)
        if protected.any() and protected[component].any():
            continue
        is_source_wall = bool(allowed is not None and allowed[component].any())
        if allowed is not None and not is_source_wall:
            continue
        if not is_source_wall:
            thickness = 2.0 * float(cv2.distanceTransform(mask, cv2.DIST_L2, 5).max())
            if thickness > solid_px:
                continue
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            continue
        candidate = np.zeros_like(mask)
        drew = False
        for contour in contours:
            approx = cv2.approxPolyDP(contour, epsilon_px, True).reshape(-1, 2)
            if len(approx) < 3:      # tường thẳng 2 đỉnh — giữ nguyên, không xoá component
                continue
            if p.snap_deg > 0:
                approx = _snap_edges(approx, p.snap_deg, min_len)
            segments += len(approx)
            cv2.drawContours(candidate, [approx.reshape(-1, 1, 2)], -1, 1, thickness=cv2.FILLED)
            drew = True
        if not drew:
            continue
        # Giới hạn thay đổi trong vùng lân cận component; giữ lõi để không mất góc/đứt tường.
        neighbor = cv2.dilate(mask, np.ones((3, 3), np.uint8)).astype(bool)
        candidate = (candidate.astype(bool) & neighbor)
        candidate |= mask.astype(bool) & (cv2.erode(mask, np.ones((3, 3), np.uint8)) > 0)
        out[mask.astype(bool)] = 0
        out[candidate] = 2
        walls += 1
    if protected.any():
        out[protected] = 2
    method = "douglas_peucker+angle_snap" if p.snap_deg > 0 else "douglas_peucker_keep_direction"
    return out, {"walls_regularized": walls, "segments": segments,
                 "epsilon_px": round(epsilon_px, 2), "snap_deg": p.snap_deg,
                 "method": method}


def _accept_change(before: np.ndarray, after: np.ndarray, resolution: float,
                   p: WorkingNormalizeParams) -> tuple[bool, list[str], dict[str, Any]]:
    """Guardrail Normalize: không mất vật cản, không hẹp lối đi quá ngưỡng."""
    from .map_quality import guardrail, measure_map

    reasons: list[str] = []
    occ_before = int(np.count_nonzero(before == 2))
    occ_after = int(np.count_nonzero(after == 2))
    if occ_before > 0:
        reduction = 100.0 * (occ_before - occ_after) / occ_before
        if reduction > p.max_area_reduction_pct:
            reasons.append(f"vật cản giảm {reduction:.1f}% (> {p.max_area_reduction_pct:g}%)")
    gate = guardrail(
        before, after, resolution,
        max_free_change_pct=p.max_free_change_pct,
        max_occupied_change_pct=p.max_occupied_increase_pct,
        max_bottleneck_loss_m=p.max_bottleneck_loss_m,
        min_bottleneck_m=p.min_bottleneck_m,
        robot_radius_m=p.robot_radius_m,
    )
    reasons.extend(gate["reasons"])
    metrics = {
        "before": measure_map(before, resolution).__dict__,
        "after": measure_map(after, resolution).__dict__,
        "occupied_reduction_pct": round(
            100.0 * (occ_before - occ_after) / max(1, occ_before), 2),
        "guardrail": gate,
    }
    return (not reasons), reasons, metrics


def normalize_working_map(
    classes: np.ndarray,
    resolution: float,
    params: WorkingNormalizeParams | None = None,
    *,
    reference_mask: np.ndarray | None = None,
    protected_mask: np.ndarray | None = None,
    reference_info: dict[str, Any] | None = None,
) -> WorkingNormalizeResult:
    """Chuẩn hoá 2D trên grid hiện hành (ADR-082); KHÔNG đọc/ghi file.

    Pipeline opt-in (UI truyền `reference_mask` từ map SLAM gốc):
    0. resample map gốc về grid working → khôi phục ô vật cản, phân loại tường/đồ đặc;
    1. đưa ô quan sát nằm ngoài thân map về CHƯA BIẾT (hình học ảo xử lý ở UI);
    2. nối khe nhỏ, Douglas-Peucker KHÔNG snap góc, chỉ trên tường của map gốc;
    3. làm mỏng tường tới 3 cm nhưng không dưới `min_thickness_cells` (2 ô), khôi phục đồ đặc;
    4. guardrail so với baseline đã lấy map gốc làm chuẩn; nếu vi phạm → trả map cũ.
    """
    from .map_cleanup import bridge_wall_gaps
    from .map_quality import wall_thickness_stats
    from .wall_thickness import ThicknessReductionParams, reduce_wall_thickness

    p = params or WorkingNormalizeParams()
    before = np.asarray(classes, dtype=np.uint8).copy()
    if before.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")
    res = float(resolution)

    ref = None if reference_mask is None else np.asarray(reference_mask, dtype=np.uint8)
    if ref is not None and ref.shape != before.shape:
        raise ValueError("reference_mask phải cùng shape với classes")
    if protected_mask is not None:
        protected = np.asarray(protected_mask, dtype=bool)
        if protected.shape != before.shape:
            raise ValueError("protected_mask phải cùng shape với classes")
        _wall_like = np.zeros(before.shape, dtype=bool)
    elif ref is not None:
        protected, _wall_like = classify_reference_obstacles(
            ref, res, float(p.solid_thickness_cm) / 100.0)
    else:
        protected = np.zeros(before.shape, dtype=bool)
        _wall_like = np.zeros(before.shape, dtype=bool)

    cleared, outside_removed = clear_outside_observed(before, protected, margin_cells=2)
    baseline = cleared.copy()
    restored_cells = 0
    if ref is not None:
        restored_cells = int(np.count_nonzero((ref == 2) & (baseline != 2)))
        baseline[ref == 2] = 2

    gap = max(0, int(round(p.gap_close_cm / 100.0 / res)))
    thickness = max(1, int(round(0.03 / res)))
    stage = baseline.copy()
    bridged = 0
    if gap > 0:
        occ = stage == 2
        bridged_mask, bridged = bridge_wall_gaps(occ, gap + thickness + 2, thickness)
        stage[bridged_mask & ~occ] = 2

    report: dict[str, Any] = {
        "resolution_m": res,
        "params": {
            "gap_close_cm": p.gap_close_cm,
            "target_thickness_cm": p.target_thickness_cm,
            "min_thickness_cells": p.min_thickness_cells,
            "max_reduction_pct": p.max_reduction_pct,
            "contour_epsilon_m": p.contour_epsilon_m,
            "snap_deg": p.snap_deg,
            "source_slam_yaml": p.source_slam_yaml,
        },
        "source": dict(reference_info or {}),
        "source_obstacle_cells": int(np.count_nonzero(ref == 2)) if ref is not None else 0,
        "protected_obstacle_cells": int(np.count_nonzero(protected)),
        "source_wall_cells": int(np.count_nonzero(_wall_like)),
        "restored_cells_from_source": restored_cells,
        "outside_cells_cleared": int(outside_removed),
        "gap_cells_bridged": int(bridged),
        "specks_removed": 0,
        "segments_straightened": 0,
    }

    # ADR-082: mục tiêu 3 cm, nhưng KHÔNG mỏng hơn 2 ô grid (resolution thấp ⇒ auto nâng).
    target_cm = max(
        float(p.target_thickness_cm),
        float(p.min_thickness_cells) * res * 100.0,
    )
    thinning = ThicknessReductionParams(
        target_thickness_m=target_cm / 100.0,
        max_reduction_pct=float(p.max_reduction_pct),
        solid_thickness_m=float(p.solid_thickness_cm) / 100.0,
        preserve_thin_walls=True,
        preserve_unknown=True,
        # Cho phép tường 3 ô ở resolution thấp (skeleton ngắn hơn nên mean ~3.2 ô),
        # nhưng vẫn chặn vật đặc >= 4 ô và không vượt ngưỡng solid_thickness.
        max_mean_thickness_m=min(
            float(p.solid_thickness_cm) / 100.0 - 0.01,
            max(0.15, target_cm / 100.0,
                (float(p.min_thickness_cells) + 2.0) * res) + 1e-6,
        ),
        min_wall_aspect=3.0,
        min_component_area_m2=0.01,
    )
    contour_report: dict[str, Any] = {"applied": False, "reason": "disabled"}
    if p.vectorize_contours:
        allowed = _wall_like if ref is not None else None
        candidate, vreport = _regularize_wall_contours(stage, res, p, protected, allowed)
        ok_c, reasons_c, metrics_c = _accept_change(baseline, candidate, res, p)
        if ok_c:
            stage = candidate
            contour_report = {"applied": True, **vreport}
        else:
            contour_report = {"applied": False, "reason": "; ".join(reasons_c), **vreport}

    stage, thickness_report = reduce_wall_thickness(stage, res, thinning)
    if protected.any():
        stage[protected] = 2
    report["wall_thickness"] = thickness_report

    after = np.asarray(stage, dtype=np.uint8)
    ok, reasons, metrics = _accept_change(baseline, after, res, p)
    report.update({
        "contour_regularization": contour_report,
        "metrics": metrics,
        "wall_thickness_before": wall_thickness_stats(before, res),
        "wall_thickness_baseline": wall_thickness_stats(baseline, res),
        "wall_thickness_after": wall_thickness_stats(after, res),
        "target_thickness_cm_applied": round(target_cm, 2),
        "changed_cells": int(np.count_nonzero(after != before)),
        "accepted": ok,
    })
    if not ok:
        return WorkingNormalizeResult(before.copy(), before, 0, report, False, reasons)
    return WorkingNormalizeResult(after, before, int(report["changed_cells"]), report, True, [])


def is_already_normalized_map(yaml_path: str | Path) -> bool:
    """Phát hiện map đã normalized để tránh normalize lặp (gây map quá mịn/lag)."""
    path = Path(yaml_path).expanduser().resolve()
    stem = path.stem
    if "_normalized" in stem:
        return True
    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except Exception:
        return False
    return isinstance(config.get("mecanum_normalization"), dict)


@dataclass
class NormalizedPreview:
    source_yaml: Path
    source_image: Path
    output_yaml: Path
    output_image: Path
    scale: int
    before_classes: np.ndarray
    after_classes: np.ndarray
    before_pixels: np.ndarray
    after_pixels: np.ndarray
    source_config: dict[str, Any]
    normalized_config: dict[str, Any]


def _atomic_write_image(path: Path, image: np.ndarray) -> None:
    fd, temporary = tempfile.mkstemp(prefix=f".{path.stem}_", suffix=path.suffix, dir=path.parent)
    os.close(fd)
    try:
        if not cv2.imwrite(temporary, image):
            raise OSError(f"Không ghi được ảnh map: {path}")
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _atomic_write_yaml(path: Path, config: dict[str, Any]) -> None:
    fd, temporary = tempfile.mkstemp(prefix=f".{path.stem}_", suffix=path.suffix, dir=path.parent)
    os.close(fd)
    try:
        Path(temporary).write_text(
            yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8"
        )
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _stats(classes: np.ndarray) -> dict[str, int]:
    return {
        "occupied": int(np.count_nonzero(classes == 2)),
        "free": int(np.count_nonzero(classes == 0)),
        "unknown": int(np.count_nonzero(classes == 1)),
        "total": int(classes.size),
    }


def preview_normalize_saved_map(yaml_path: str | Path) -> NormalizedPreview:
    """Tính bản đồ normalized trong bộ nhớ, KHÔNG ghi file."""
    source_yaml = Path(yaml_path).expanduser().resolve()
    config = yaml.safe_load(source_yaml.read_text(encoding="utf-8")) or {}
    if is_already_normalized_map(source_yaml):
        raise ValueError(
            f"Map '{source_yaml.name}' đã là bản normalized. "
            "Không normalize lần 2 vì sẽ tạo map quá mịn/gây lag. "
            "Hãy dùng bản gốc hoặc bản normalized_4x hiện có."
        )
    source_image = Path(str(config["image"]))
    if not source_image.is_absolute():
        source_image = source_yaml.parent / source_image
    grayscale = cv2.imread(str(source_image), cv2.IMREAD_GRAYSCALE)
    if grayscale is None or grayscale.size == 0:
        raise ValueError(f"Không đọc được ảnh occupancy: {source_image}")

    width, height = grayscale.shape[1], grayscale.shape[0]
    scale = NORMALIZATION_SCALE
    src_res = float(config.get("resolution", 0.05))
    target_res = src_res / max(scale, 1)
    if target_res < MIN_NORMALIZED_RESOLUTION_M:
        scale = max(1, int(src_res / MIN_NORMALIZED_RESOLUTION_M))
        target_res = src_res / max(scale, 1)
        if target_res < MIN_NORMALIZED_RESOLUTION_M:
            raise ValueError(
                f"Resolution nguồn {src_res} m/ô đã quá mịn; không normalize thêm (ngưỡng {MIN_NORMALIZED_RESOLUTION_M} m/ô)."
            )
    if width * height * scale * scale > MAX_NORMALIZED_PIXELS:
        scale = max(1, int((MAX_NORMALIZED_PIXELS / (width * height)) ** 0.5))
    target_res = src_res / max(scale, 1)
    if target_res < MIN_NORMALIZED_RESOLUTION_M:
        raise ValueError(
            f"Không thể normalize an toàn: resolution kết quả {target_res:.5f} m/ô < {MIN_NORMALIZED_RESOLUTION_M} m/ô. "
            "Dùng map gốc hoặc bản normalized hiện có."
        )

    free_threshold = float(config.get("free_thresh", 0.25))
    occupied_threshold = float(config.get("occupied_thresh", 0.65))
    negate = bool(int(config.get("negate", 0)))
    probability = grayscale.astype(np.float32) / 255.0
    if not negate:
        probability = 1.0 - probability
    classes = np.ones(grayscale.shape, dtype=np.uint8)
    classes[probability <= free_threshold] = 0
    classes[probability >= occupied_threshold] = 2

    occupied = (classes == 2).astype(np.uint8) * 255
    contour_result = cv2.findContours(occupied, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    contours, hierarchy = contour_result[-2], contour_result[-1]
    if scale > 1:
        output_size = (width * scale, height * scale)
        normalized_classes = cv2.resize(classes, output_size, interpolation=cv2.INTER_NEAREST)
        normalized_occupied = np.zeros((height * scale, width * scale), dtype=np.uint8)
        if hierarchy is not None:
            for index, contour in enumerate(contours):
                depth, parent = 0, int(hierarchy[0][index][3])
                while parent >= 0:
                    depth += 1
                    parent = int(hierarchy[0][parent][3])
                epsilon = max(0.1, scale * 0.30)
                polygon = cv2.approxPolyDP(contour, epsilon, True).astype(np.float32) * scale
                polygon = np.rint(polygon).astype(np.int32)
                cv2.drawContours(
                    normalized_occupied, [polygon], -1,
                    255 if depth % 2 == 0 else 0, thickness=cv2.FILLED,
                )
        known = normalized_classes != 1
        normalized_classes[(normalized_occupied > 0) & known] = 2
        original_obstacles = cv2.resize(occupied, output_size, interpolation=cv2.INTER_NEAREST) > 0
        normalized_classes[original_obstacles] = 2
    else:
        normalized_classes = classes

    unknown_pixel = round(0.5 * 255)
    pixels = np.empty(normalized_classes.shape, dtype=np.uint8)
    if negate:
        pixels[normalized_classes == 0] = 0
        pixels[normalized_classes == 1] = unknown_pixel
        pixels[normalized_classes == 2] = 255
    else:
        pixels[normalized_classes == 0] = 255
        pixels[normalized_classes == 1] = unknown_pixel
        pixels[normalized_classes == 2] = 0

    stem = source_yaml.stem
    if stem.endswith("_normalized"):
        stem = stem[: -len("_normalized")]
    output_yaml = source_yaml.with_name(f"{stem}_normalized_4x.yaml")
    output_image = output_yaml.with_suffix(".pgm")
    normalized_config = dict(config)
    normalized_config["image"] = output_image.name
    normalized_config["resolution"] = float(config.get("resolution", 0.05)) / scale
    normalized_config["mode"] = "trinary"
    normalized_config["mecanum_normalization"] = {
        "source": source_yaml.name,
        "scale": scale,
        "method": "occupancy contour simplification with unknown-cell preservation",
    }
    return NormalizedPreview(
        source_yaml=source_yaml,
        source_image=source_image,
        output_yaml=output_yaml,
        output_image=output_image,
        scale=scale,
        before_classes=classes,
        after_classes=normalized_classes,
        before_pixels=grayscale,
        after_pixels=pixels,
        source_config=dict(config),
        normalized_config=normalized_config,
    )


def write_normalized_map_preview(preview: NormalizedPreview, output_yaml: str | Path | None = None) -> Path:
    """Ghi preview ra file. Mặc định Save As, không ghi đè source."""
    target_yaml = Path(output_yaml).expanduser().resolve() if output_yaml else preview.output_yaml
    target_image = target_yaml.with_suffix(preview.output_image.suffix)
    if target_yaml.resolve() == preview.source_yaml.resolve() or target_image.resolve() == preview.source_image.resolve():
        raise ValueError("Không được ghi đè map gốc; hãy dùng Save As sang file mới.")
    config = dict(preview.normalized_config)
    config["image"] = target_image.name
    _atomic_write_image(target_image, preview.after_pixels)
    _atomic_write_yaml(target_yaml, config)
    return target_yaml


def normalize_saved_map(yaml_path: str | Path, output_yaml: str | Path | None = None) -> Path:
    """Tương thích cũ: tạo preview và ghi file mới (mặc định Save As)."""
    preview = preview_normalize_saved_map(yaml_path)
    return write_normalized_map_preview(preview, output_yaml=output_yaml)
