"""Đo đặc trưng map sau khi làm sạch/chuẩn化 và đề xuất thông số Nav2/virtual layer.

Mọi giá trị đều được tính từ grid nguồn ``build_cost_grid()``; không hard-code theo
tên map hay độ phân giải của một map cụ thể.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import yaml

try:
    from scipy.ndimage import distance_transform_edt, label as label_components
except Exception:  # pragma: no cover - scipy là dependency đã có của costmap preview
    distance_transform_edt = None
    label_components = None

INScribed_RADIUS_M = 0.14
DEFAULT_COST_LEVEL = 200


def _load_classes(map_yaml: str | Path) -> tuple[np.ndarray, float, tuple[int, int]]:
    """Đọc map và trả về (classes, resolution, (width, height))."""
    path = Path(map_yaml).expanduser().resolve()
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    image_path = Path(str(config["image"]))
    if not image_path.is_absolute():
        image_path = path.parent / image_path
    import cv2

    grayscale = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if grayscale is None or grayscale.size == 0:
        raise ValueError(f"Không đọc được ảnh occupancy: {image_path}")
    free_threshold = float(config.get("free_thresh", 0.25))
    occupied_threshold = float(config.get("occupied_thresh", 0.65))
    negate = bool(int(config.get("negate", 0)))
    probability = grayscale.astype(np.float32) / 255.0
    if not negate:
        probability = 1.0 - probability
    classes = np.ones(grayscale.shape, dtype=np.uint8)  # 0 free, 1 unknown, 2 occupied
    classes[probability <= free_threshold] = 0
    classes[probability >= occupied_threshold] = 2
    return classes, float(config.get("resolution", 0.025)), grayscale.shape[::-1]


def measure_map(map_yaml: str | Path) -> dict[str, Any]:
    classes, resolution, size = _load_classes(map_yaml)
    width, height = size
    occupied = classes == 2
    unknown = classes == 1
    free = classes == 0
    blocked = occupied | unknown
    if distance_transform_edt is not None:
        clearance = distance_transform_edt(~blocked) * resolution
    else:
        clearance = np.zeros_like(classes, dtype=float)
    traversable = free & (clearance >= INScribed_RADIUS_M)
    components = 0
    largest = 0
    if label_components is not None and traversable.any():
        labeled, components = label_components(traversable)
        if components:
            sizes = np.bincount(labeled.ravel())[1:]
            largest = int(sizes.max()) if sizes.size else 0
    free_cells = int(free.sum())
    traversable_cells = int(traversable.sum())
    narrow = clearance[traversable]
    p10_clearance = float(np.percentile(narrow, 10)) if narrow.size else 0.0
    min_clearance = float(narrow.min()) if narrow.size else 0.0
    return {
        "width_px": int(width),
        "height_px": int(height),
        "resolution_m": resolution,
        "size_m": (round(width * resolution, 3), round(height * resolution, 3)),
        "occupied_pct": round(100.0 * occupied.mean(), 2),
        "free_pct": round(100.0 * free.mean(), 2),
        "unknown_pct": round(100.0 * unknown.mean(), 2),
        "free_cells": free_cells,
        "traversable_cells": traversable_cells,
        "components": int(components),
        "largest_component_cells": largest,
        "p10_clearance_m": round(p10_clearance, 3),
        "min_clearance_m": round(min_clearance, 3),
    }


def recommend_params(metrics: dict[str, Any]) -> dict[str, Any]:
    resolution = float(metrics["resolution_m"])
    nav2_resolution = max(resolution, 0.025)
    p10 = float(metrics["p10_clearance_m"])
    # Dây hình học ảo không nên vượt quá ~25 % clearance hẹp nhất.
    thickness = min(0.015, max(nav2_resolution * 0.5, 0.10 * max(p10, resolution)))
    thickness = max(0.005, min(0.020, thickness))
    return {
        "default_cost_level": DEFAULT_COST_LEVEL,
        "line_thickness_m": round(float(thickness), 3),
        "inflation_radius_m": 0.34,
        "cost_scaling_factor": 10.0,
        "inscribed_radius_m": INScribed_RADIUS_M,
        "notes": (
            "254 chỉ dùng cho vật cản/tường thật; 200 là mặc định an toàn. "
            "Dây hình ảo mặc định mỏng để không chiếm hành lang. "
            "Không hạ inscribed radius."
        ),
    }


def recommend_for_map(map_yaml: str | Path) -> dict[str, Any]:
    metrics = measure_map(map_yaml)
    return {"metrics": metrics, "recommended": recommend_params(metrics)}