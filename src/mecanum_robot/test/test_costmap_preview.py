"""Test costmap preview: công thức inflation, cost ảnh hướng, hình học ảo, probe."""
import numpy as np
import pytest

from mecanum_robot.costmap_preview import (
    INSCRIBED,
    LETHAL,
    NO_INFORMATION,
    CostmapParams,
    build_cost_grid,
    cost_rgb,
    probe_cost,
    render_cost_grid,
    render_costmap_target,
)
from mecanum_robot.costmap_palette import (
    RVIZ_COSTMAP_FREE_STANDIN_RGB, RVIZ_COSTMAP_INSCRIBED_RGB,
    RVIZ_COSTMAP_LETHAL_RGB, RVIZ_COSTMAP_UNKNOWN_RGB,
    costmap_byte_rgb, rviz_costmap_byte_rgb,
)
from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN
from mecanum_robot.virtual_geometry import VirtualGeometryStore


def _room(width=100, height=100):
    classes = np.full((height, width), FREE, dtype=np.uint8)
    classes[:, :2] = UNKNOWN
    classes[:, -2:] = UNKNOWN
    classes[:2, :] = UNKNOWN
    classes[-2:, :] = UNKNOWN
    classes[:, 48:52] = OCCUPIED      # tường dọc giữa, dày 4 ô = 0.20 m
    return classes


def test_byte_lut_is_monotonic_and_matches_rviz_zip_palette():
    """ADR-083: canvas tool chỉnh bản đồ dùng LUT zip RViz; palette pastel runtime giữ nguyên."""
    assert cost_rgb(0) == rviz_costmap_byte_rgb(0) == RVIZ_COSTMAP_FREE_STANDIN_RGB
    assert cost_rgb(255) == rviz_costmap_byte_rgb(255) == RVIZ_COSTMAP_UNKNOWN_RGB
    assert cost_rgb(254) == rviz_costmap_byte_rgb(254) == RVIZ_COSTMAP_LETHAL_RGB
    assert cost_rgb(253) == rviz_costmap_byte_rgb(253) == RVIZ_COSTMAP_INSCRIBED_RGB
    # ADR-072: cloud/RViz runtime vẫn dùng palette cũ, KHÔNG đổi theo canvas.
    assert costmap_byte_rgb(254) == (147, 45, 157)
    assert costmap_byte_rgb(253) == (154, 239, 248)
    ramp = [cost_rgb(c) for c in range(1, 253)]
    assert all(ramp[i][0] <= ramp[i + 1][0] for i in range(len(ramp) - 1))
    assert all(ramp[i][2] >= ramp[i + 1][2] for i in range(len(ramp) - 1))
    assert cost_rgb(1) == (2, 0, 253)
    assert cost_rgb(252) == (249, 0, 6)


def test_inflation_matches_nav2_levels():
    classes = _room()
    params = CostmapParams(inscribed_radius_m=0.14, inflation_radius_m=0.25, cost_scaling_factor=12.0)
    cost, used = build_cost_grid(classes, 0.05, params=params)
    assert used == params
    assert np.all(cost[:, 48:52] == LETHAL)
    # cách tường 1 ô (0.05 m) ⇒ inscribed 253
    assert cost[50, 47] == INSCRIBED
    # cách 0.15 m (3 ô) ⇒ vùng chi phí mềm 1..252
    assert 1 <= cost[50, 45] <= 252
    # cách 0.40 m (8 ô) ⇒ ngoài inflation
    assert cost[50, 40] == 0
    # chưa biết giữ 255
    assert np.all(cost[:, :2] == NO_INFORMATION)


def test_virtual_shape_is_placed_in_map_frame_and_does_not_lower_cost():
    classes = np.full((100, 100), FREE, dtype=np.uint8)
    store = VirtualGeometryStore()
    store.add("circle", [(1.0, 1.0)], cost=254, radius_m=0.2)
    origin = (-2.0, -2.0, 0.0)
    # Chốt tham số cũ ở test hình học: default inflation đã đổi 0.25 → 0.35 m (2026-11-22).
    params = CostmapParams(inflation_radius_m=0.25, cost_scaling_factor=12.0)
    base, _ = build_cost_grid(classes, 0.05, origin=origin, params=params)
    with_shape, _ = build_cost_grid(classes, 0.05, store.shapes, origin=origin, params=params, include_virtual=True)
    assert base.max() == 0
    assert int((with_shape == 254).sum()) > 0
    assert probe_cost(with_shape, 0.05, 1.0, 1.0, origin=origin)["cost"] == 254
    # ra ngoài bán kính 0.2 m phải không còn lethal
    assert probe_cost(with_shape, 0.05, 1.5, 1.0, origin=origin)["cost"] == 0


def test_soft_cost_shape_does_not_inflate():
    classes = np.full((100, 100), FREE, dtype=np.uint8)
    store = VirtualGeometryStore()
    store.add("circle", [(1.0, 1.0)], cost=128, radius_m=0.2)
    cost, _ = build_cost_grid(classes, 0.05, store.shapes, origin=(-2.0, -2.0, 0.0), include_virtual=True)
    assert probe_cost(cost, 0.05, 1.0, 1.0, origin=(-2.0, -2.0, 0.0))["cost"] == 128
    assert probe_cost(cost, 0.05, 1.4, 1.0, origin=(-2.0, -2.0, 0.0))["cost"] == 0


def test_render_and_probe_label():
    classes = _room()
    cost, _ = build_cost_grid(classes, 0.05)
    rgb = render_cost_grid(cost, scale=2)
    assert rgb.shape == (200, 200, 3)
    assert tuple(rgb[100, 100]) == cost_rgb(int(cost[50, 50]))
    result = probe_cost(cost, 0.05, 1.0, 1.0)
    assert result["cost"] is not None and "label" in result
    assert probe_cost(cost, 0.05, 99.0, 99.0)["cost"] is None


def test_target_render_uses_cost_grid_and_virtual_lethal_magenta():
    classes = np.full((100, 100), FREE, dtype=np.uint8)
    classes[10:13, 10:13] = OCCUPIED          # gần mép TRÊN của ảnh
    store = VirtualGeometryStore()
    store.add("circle", [(0.5, 0.5)], cost=254, radius_m=0.10)
    cost, _ = build_cost_grid(classes, 0.05, store.shapes, origin=(0.0, 0.0, 0.0), include_virtual=True)
    rgb = render_costmap_target(cost, scale=2)
    assert rgb.shape == (200, 200, 3)
    # Render lấy trực tiếp từ cost: ô lethal → magenta, không bị lật.
    assert tuple(rgb[22, 22]) != (232, 232, 232)
    assert tuple(rgb[170, 170]) == (232, 232, 232)
    # Tâm hình tròn world (0.5, 0.5) ⇒ hàng 90, cột 10 (ảnh) ⇒ pixel phóng ×2.
    assert tuple(rgb[181, 21]) == RVIZ_COSTMAP_LETHAL_RGB


def test_real_map_cost_has_free_inscribed_gradient():
    import yaml
    from pathlib import Path
    import cv2
    from mecanum_robot.map_cleanup import classes_from_gray
    from mecanum_robot.map_cleanup_v2 import CleanV2Params, clean_nav2_map_v2

    map_yaml = Path.home() / "maps" / "quan_map_normalized.yaml"
    if not map_yaml.is_file():
        pytest.skip("map thật không tồn tại")
    cfg = yaml.safe_load(map_yaml.read_text())
    gray = cv2.imread(str(map_yaml.parent / cfg["image"]), cv2.IMREAD_GRAYSCALE)
    classes = classes_from_gray(gray, float(cfg["free_thresh"]), float(cfg["occupied_thresh"]), bool(int(cfg["negate"])))
    clean = clean_nav2_map_v2(classes, float(cfg["resolution"]), CleanV2Params())
    cost, _ = build_cost_grid(clean.classes, float(cfg["resolution"]), CostmapParams())
    assert np.count_nonzero(cost == 0) > 0
    assert np.count_nonzero(cost == 253) > 0
    assert np.count_nonzero((cost >= 1) & (cost <= 252)) > 0
    assert np.all(cost[clean.classes == OCCUPIED] == 254)


def test_render_is_exact_lut_of_cost():
    classes = _room()
    cost, _ = build_cost_grid(classes, 0.05)
    rgb = render_costmap_target(cost, scale=3)
    lut = np.array([cost_rgb(v) for v in range(256)], dtype=np.uint8)
    expected = lut[np.clip(cost, 0, 255).astype(np.uint8)]
    assert np.array_equal(rgb[::3, ::3], expected)


def test_virtual_cost_254_inflates_and_low_cost_does_not():
    classes = np.full((80, 80), FREE, dtype=np.uint8)
    origin = (-2.0, -2.0, 0.0)
    store = VirtualGeometryStore()
    store.add("circle", [(1.0, 1.0)], cost=254, radius_m=0.20)
    cost254, _ = build_cost_grid(classes, 0.05, store.shapes, origin=origin, include_virtual=True)
    assert probe_cost(cost254, 0.05, 1.0, 1.0, origin=origin)["cost"] == 254
    assert probe_cost(cost254, 0.05, 1.25, 1.0, origin=origin)["cost"] == 253
    assert 1 <= probe_cost(cost254, 0.05, 1.35, 1.0, origin=origin)["cost"] <= 252
    assert probe_cost(cost254, 0.05, 1.7, 1.0, origin=origin)["cost"] == 0

    classes2 = np.full((80, 80), FREE, dtype=np.uint8)
    store2 = VirtualGeometryStore()
    store2.add("circle", [(1.0, 1.0)], cost=128, radius_m=0.20)
    cost128, _ = build_cost_grid(classes2, 0.05, store2.shapes, origin=origin, include_virtual=True)
    assert probe_cost(cost128, 0.05, 1.0, 1.0, origin=origin)["cost"] == 128
    assert probe_cost(cost128, 0.05, 1.2, 1.0, origin=origin)["cost"] == 128
    assert probe_cost(cost128, 0.05, 1.25, 1.0, origin=origin)["cost"] == 0

    classes3 = np.full((80, 80), FREE, dtype=np.uint8)
    store3 = VirtualGeometryStore()
    store3.add("circle", [(1.0, 1.0)], cost=254, radius_m=0.20)
    store3.add("circle", [(1.0, 1.0)], cost=128, radius_m=0.30)
    costboth, _ = build_cost_grid(classes3, 0.05, store3.shapes, origin=origin, include_virtual=True)
    assert probe_cost(costboth, 0.05, 1.0, 1.0, origin=origin)["cost"] == 254

