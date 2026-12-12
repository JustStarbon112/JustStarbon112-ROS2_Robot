"""Sinh hình học ảo tự động từ vật cản trong map SLAM (ADR-057).

Chiến lược an toàn: chỉ tạo **đường viền mỏng** sát mép vật cản, `COST:200`.
Không tô đầy vật cản bằng `254` vì static layer đã lethal ô đó rồi; chồng thêm
`254` chỉ inflate trùng ~0.34 m và dễ chặn hành lang hẹp.

Độ dày không hard-code theo tên map: lấy từ :mod:`map_calibration`
(phụ thuộc `resolution` và clearance p10 của chính map đang mở).
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from .map_calibration import measure_map, recommend_params
from .map_cleanup import OCCUPIED, classes_from_gray
from .map_coords import map_meta_from_config, pixel_to_world
from .virtual_geometry import VirtualShape

AUTO_SOURCE = "slam_auto"
AUTO_COST = 200
# WKT của plugin không mang field `source`; dùng dải ID riêng để lần mở sau
# vẫn nhận diện được hình tự sinh và thay thế chúng mà không đụng hình vẽ tay.
AUTO_ID_BASE = 10000
MIN_AREA_M2 = 0.01
MAX_SHAPES = 120


def _load_occupancy(map_yaml: str | Path) -> tuple[np.ndarray, Any]:
    """Đọc ảnh + classes (cùng quy tắc với tool chỉnh bản đồ) và metadata toạ độ."""
    path = Path(map_yaml).expanduser().resolve()
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    image_ref = Path(str(config["image"]))
    if not image_ref.is_absolute():
        image_ref = path.parent / image_ref
    gray = cv2.imread(str(image_ref), cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.size == 0:
        raise ValueError(f"Không đọc được ảnh occupancy: {image_ref}")
    classes = classes_from_gray(
        gray,
        float(config.get("free_thresh", 0.25)),
        float(config.get("occupied_thresh", 0.65)),
        bool(int(config.get("negate", 0))),
    )
    meta = map_meta_from_config(config, int(gray.shape[1]), int(gray.shape[0]))
    return classes, meta


def obstacle_contour_shapes(
    map_yaml: str | Path,
    *,
    cost: int = AUTO_COST,
    min_area_m2: float = MIN_AREA_M2,
    max_shapes: int = MAX_SHAPES,
) -> tuple[list[VirtualShape], dict[str, Any]]:
    """Trả (danh sách hình viền vật cản, báo cáo số đo).

    Mỗi hình là ``LINESTRING`` khép kín có ``THICKNESS`` (bán kính) để plugin vẽ
    một dải mỏng quanh vật cản. Không dùng ``POLYGON`` mở vì plugin bỏ
    ``THICKNESS`` và ép bán kính 0.05 m (ADR-060). Toạ độ đã đổi sang mét trong
    frame map (kể cả origin yaw).
    """
    classes, meta = _load_occupancy(map_yaml)
    resolution = float(meta.resolution)
    metrics = measure_map(map_yaml)
    thickness = float(recommend_params(metrics)["line_thickness_m"])

    occupied = (np.asarray(classes) == OCCUPIED).astype(np.uint8)
    # RETR_LIST chứ không RETR_EXTERNAL: tường bao là một vòng kín, RETR_EXTERNAL
    # sẽ nuốt mọi vật cản nằm bên trong vòng đó và chỉ trả 1 contour lớn.
    contours, _ = cv2.findContours(occupied, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

    # Ưu tiên vật cản lớn; giới hạn số hình để file YAML không phình.
    candidates = []
    for contour in contours:
        area_m2 = float(cv2.contourArea(contour)) * resolution * resolution
        if area_m2 < float(min_area_m2):
            continue
        perimeter_m = float(cv2.arcLength(contour, True)) * resolution
        candidates.append((area_m2, perimeter_m, contour))
    candidates.sort(key=lambda item: item[0], reverse=True)
    candidates = candidates[:max(1, int(max_shapes))]

    epsilon_px = max(1.0, 0.02 / resolution)
    shapes: list[VirtualShape] = []
    total_length_m = 0.0
    for index, (area_m2, perimeter_m, contour) in enumerate(candidates, start=1):
        approx = cv2.approxPolyDP(contour, epsilon_px, True).reshape(-1, 2)
        if len(approx) < 3:
            continue
        points = [pixel_to_world(float(px), float(py), meta) for px, py in approx]
        if points[0] != points[-1]:
            points.append(points[0])  # khép viền; store sẽ tách thành đoạn 2 điểm
        if len(points) < 4:
            continue
        shape = VirtualShape(
            kind="line",
            points=tuple(points),
            cost=int(cost),
            id=AUTO_ID_BASE + index,
            closed=True,
            thickness_m=thickness,
            source=AUTO_SOURCE,
            name=f"slam_obstacle_{index:03d}",
            group_id=f"auto_obstacle_{index:03d}",
        )
        shapes.append(shape)
        total_length_m += perimeter_m

    report = {
        "count": len(shapes),
        "cost": int(cost),
        "thickness_m": round(thickness, 4),
        "resolution_m": round(resolution, 5),
        "p10_clearance_m": float(metrics.get("p10_clearance_m", 0.0)),
        "total_length_m": round(total_length_m, 3),
        "skipped_small": int(len(contours) - len(candidates)),
    }
    return shapes, report
