"""ADR-082/083 — normalize theo map SLAM gốc, cắt hình ảo, palette RViz trên canvas."""
import json

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from mecanum_robot import nav2_virtual  # noqa: E402
from mecanum_robot.costmap_palette import (  # noqa: E402
    RVIZ_COSTMAP_UNKNOWN_RGB, costmap_byte_rgb,
)
from mecanum_robot.costmap_preview import cost_rgb  # noqa: E402
from mecanum_robot.map_normalizer import (  # noqa: E402
    WorkingNormalizeParams, _regularize_wall_contours, classify_reference_obstacles,
    find_source_slam_map, normalize_working_map, source_classes_on_grid,
)
from mecanum_robot.virtual_geometry import (  # noqa: E402
    VirtualShape, clip_virtual_shapes_to_observed,
)


def _write_map(tmp_path, name, image, resolution=0.05, origin=(0.0, 0.0, 0.0)):
    image_path = tmp_path / f"{name}.pgm"
    assert cv2.imwrite(str(image_path), image)
    yaml_path = tmp_path / f"{name}.yaml"
    yaml_path.write_text(
        f"image: {image_path.name}\nmode: trinary\nresolution: {resolution}\n"
        f"origin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n",
        encoding="utf-8",
    )
    return yaml_path


def test_find_source_slam_map_from_normalization_metadata(tmp_path):
    raw = np.full((20, 20), 205, np.uint8)
    raw[5:15, 5:15] = 254
    source = _write_map(tmp_path, "room", raw)
    normalized = tmp_path / "room_normalized_4x.yaml"
    normalized.write_text(
        f"image: room_normalized_4x.pgm\nmode: trinary\nresolution: 0.0125\n"
        "origin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
        "mecanum_normalization:\n"
        f"  source: {source.name}\n  scale: 4\n",
        encoding="utf-8",
    )
    found, why = find_source_slam_map(normalized)
    assert found is not None and found.resolve() == source.resolve()
    assert "mecanum_normalization.source" in why

    missing, reason = find_source_slam_map(source)
    assert missing is None
    assert "không tìm thấy map SLAM gốc" in reason


def test_reference_mask_resamples_to_current_grid(tmp_path):
    raw = np.full((20, 20), 128, np.uint8)      # 205 bị Humble đọc nhầm thành free
    raw[2:18, 2:18] = 254
    raw[8:11, 8:11] = 0
    source = _write_map(tmp_path, "room", raw)

    sampled, info = source_classes_on_grid(source, (80, 80), 0.0125, (0.0, 0.0, 0.0))
    assert sampled.shape == (80, 80)
    assert sampled[0, 0] == 1                  # ngoài vùng quét → CHƯA BIẾT
    assert sampled[60, 60] == 0                # vùng trống được lấy mẫu
    assert sampled[35, 35] == 2                # vật cản 3×3 gốc → 12×12 ô
    assert np.all(sampled[32:44, 32:44] == 2)
    assert info["method"] == "world-coordinate nearest-neighbor"


def test_classify_reference_separates_wall_from_compact_obstacle():
    mask = np.zeros((60, 60), dtype=np.uint8)
    mask[10, 15:50] = 2                        # tường dài 1 ô
    mask[35:40, 25:30] = 2                     # vật cản đặc 5×5
    protected, wall_like = classify_reference_obstacles(mask, 0.0125, 0.25)
    assert wall_like[10, 30] and not wall_like[37, 27]
    assert protected[37, 27] and not protected[10, 30]


def test_normalize_restores_source_obstacle_and_clears_outside():
    classes = np.full((80, 80), 1, dtype=np.uint8)
    classes[10:70, 10:70] = 0
    classes[10:13, 20:61] = 2                  # tường dày 3 ô
    classes[2:4, 2:4] = 2                      # nét vẽ ngoài map → phải xoá
    classes[40:45, 40:45] = 0                  # vật cản gốc bị xoá nhầm → phải khôi phục

    reference = np.zeros_like(classes)
    reference[10, 20:61] = 2                   # tường gốc mỏng
    reference[40:45, 40:45] = 2                # đồ đặc gốc

    params = WorkingNormalizeParams(
        target_thickness_cm=3.0, snap_deg=0.0, gap_close_cm=0.0,
        min_thickness_cells=2, vectorize_contours=True,
    )
    result = normalize_working_map(
        classes, 0.0125, params, reference_mask=reference,
        reference_info={"source_yaml": "/tmp/room.yaml"},
    )
    assert result.accepted, result.reasons
    assert result.classes[2, 2] == 1
    assert np.all(result.classes[40:45, 40:45] == 2)
    assert result.classes[10, 30] == 2
    assert result.report["outside_cells_cleared"] >= 4
    assert result.report["restored_cells_from_source"] >= 25
    assert result.report["params"]["snap_deg"] == 0.0
    assert result.report["source"]["source_yaml"] == "/tmp/room.yaml"
    assert result.report["target_thickness_cm_applied"] >= 2.5


def test_regularize_keeps_true_direction_when_snap_disabled():
    grid = np.full((40, 40), 1, dtype=np.uint8)
    for i in range(19):
        grid[10 + i, 10 + i] = 2
        grid[10 + i, 11 + i] = 2
    params = WorkingNormalizeParams(snap_deg=0.0, vectorize_contours=True)
    out, report = _regularize_wall_contours(grid, 0.05, params)
    assert report["snap_deg"] == 0.0
    assert report["method"] == "douglas_peucker_keep_direction"
    assert np.count_nonzero(out == 2) > 0


def test_clip_virtual_shapes_to_observed_rect():
    classes = np.full((20, 20), 1, dtype=np.uint8)
    classes[5:15, 5:15] = 0
    shapes = [
        VirtualShape("circle", [(0.5, 0.5)], radius_m=0.02, cost=200),
        VirtualShape("line", [(0.1, 0.5), (0.9, 0.5)], cost=254, thickness_m=0.05),
        VirtualShape("circle", [(1.5, 1.5)], radius_m=0.05, cost=254),
        VirtualShape("polygon", [(1.2, 1.2), (1.4, 1.2), (1.3, 1.4)], cost=254),
    ]
    kept, report = clip_virtual_shapes_to_observed(shapes, classes, 0.05)
    assert report["total"] == 4
    assert report["unchanged"] == 1
    assert report["clipped"] == 1
    assert report["removed"] == 2
    assert any(s.kind == "line" and s.points[0] == pytest.approx((0.25, 0.5))
               for s in kept)


def test_preview_canvas_uses_rviz_zip_lut_runtime_palette_unchanged():
    assert cost_rgb(254) == (255, 0, 255)
    assert cost_rgb(253) == (0, 255, 255)
    assert cost_rgb(255) == RVIZ_COSTMAP_UNKNOWN_RGB
    # ADR-072: cloud/RViz runtime vẫn dùng palette pastel cũ, không bị kéo theo.
    assert costmap_byte_rgb(254) == (147, 45, 157)
    assert costmap_byte_rgb(253) == (154, 239, 248)


def test_publish_forms_records_exact_saved_map_path(tmp_path, monkeypatch):
    forms = tmp_path / "room_normalized_4x_virtual_forms.yaml"
    forms.write_text("schema_version: 1\nshapes: []\nforms: []\n", encoding="utf-8")
    map_yaml = tmp_path / "room_normalized_4x.yaml"
    map_yaml.write_text("image: room_normalized_4x.pgm\nresolution: 0.0125\n", encoding="utf-8")
    monkeypatch.setattr(nav2_virtual, "META_PATH", tmp_path / "virtual_layer_meta.json")
    monkeypatch.setattr(nav2_virtual, "STABLE_FORMS", tmp_path / "virtual_layer_forms.yaml")

    nav2_virtual.publish_forms(forms, map_yaml)
    meta = json.loads((tmp_path / "virtual_layer_meta.json").read_text(encoding="utf-8"))
    assert meta["map_yaml"] == str(map_yaml.resolve())
    assert "_preclean" not in meta["map_yaml"]
