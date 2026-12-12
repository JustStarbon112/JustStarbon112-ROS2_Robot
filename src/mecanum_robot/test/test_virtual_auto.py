"""ADR-057: auto virtual contour chỉ tạo viền mềm, toạ độ theo map."""

from pathlib import Path

import cv2
import numpy as np
import yaml

from mecanum_robot.virtual_auto import (
    AUTO_COST,
    AUTO_ID_BASE,
    AUTO_SOURCE,
    obstacle_contour_shapes,
)


def _write_map(tmp_path: Path) -> Path:
    gray = np.full((80, 120), 255, dtype=np.uint8)
    cv2.rectangle(gray, (10, 10), (30, 30), 0, -1)
    cv2.rectangle(gray, (60, 45), (85, 70), 0, -1)
    cv2.rectangle(gray, (50, 5), (50, 5), 0, -1)  # 1 ô nhiễu, 0.0025 m²
    pgm = tmp_path / "synthetic.pgm"
    cv2.imwrite(str(pgm), gray)
    cfg = tmp_path / "synthetic.yaml"
    cfg.write_text(
        "image: synthetic.pgm\nresolution: 0.05\norigin: [1.0, 2.0, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
        encoding="utf-8",
    )
    return cfg


def test_obstacle_contour_shapes_are_soft_and_world_scaled(tmp_path):
    shapes, report = obstacle_contour_shapes(_write_map(tmp_path))

    assert len(shapes) >= 2
    assert report["count"] == len(shapes)
    assert report["cost"] == AUTO_COST == 200
    assert 0.005 <= report["thickness_m"] <= 0.020
    for shape in shapes:
        assert shape.kind == "line"            # LINESTRING, không phải polygon mở
        assert shape.closed is True            # dải viền khép kín, không tô đầy
        assert shape.cost == 200 and shape.cost != 254
        assert 0.005 <= shape.thickness_m <= 0.020
        assert shape.source == AUTO_SOURCE
        assert shape.id >= AUTO_ID_BASE
        assert len(shape.points) >= 4
        # origin [1, 2] + map 6 m × 4 m ⇒ mọi đỉnh nằm trong hộp này.
        assert all(1.0 <= x <= 7.0 and 2.0 <= y <= 6.0 for x, y in shape.points)


def test_obstacle_contour_shapes_ignore_tiny_specks(tmp_path):
    shapes, report = obstacle_contour_shapes(_write_map(tmp_path), min_area_m2=1.2)
    assert report["skipped_small"] >= 2   # ô nhiễu + hình vuông 1.0 m² bị bỏ
    assert len(shapes) == 1               # chỉ giữ khối 1.5625 m²
