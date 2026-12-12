"""Costmap Studio bổ sung: spec zip, palette polygon, Clean ngoài map, Normalize tường mảnh."""
from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import cv2
import numpy as np
import pytest
import yaml
from PyQt5.QtWidgets import (
    QApplication, QDoubleSpinBox, QGroupBox, QLabel, QPushButton,
)

from mecanum_robot import costmap_preview, map_cleanup
from mecanum_robot.costmap_palette import (
    costmap_byte_rgb, rviz_costmap_byte_rgb, virtual_distinct_rgb, virtual_polygon_rgb,
)
from mecanum_robot.map_normalizer import WorkingNormalizeParams, normalize_working_map
from mecanum_robot.nav2_costmap_studio import main_window
from mecanum_robot.nav2_costmap_studio.map_io import classes_from_canvas
from mecanum_robot.nav2_costmap_studio.profile import (
    DEFAULT_PRESET, PREVIEW_COLOR_MODE_RVIZ,
    PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT,
    ZIP_HYBRID_PRESET_NAME, CostmapStudioProfile, nav2_param_template, write_profile,
)
from mecanum_robot.virtual_geometry import VirtualShape


@pytest.fixture(scope="module")
def qt_app():
    return QApplication.instance() or QApplication([])


def _write_map(tmp_path, gray: np.ndarray, resolution: float, name: str):
    image = tmp_path / f"{name}.pgm"
    assert cv2.imwrite(str(image), gray)
    config = {
        "image": image.name,
        "resolution": resolution,
        "origin": [0.0, 0.0, 0.0],
        "negate": False,
        "free_thresh": 0.196,
        "occupied_thresh": 0.65,
    }
    path = tmp_path / f"{name}.yaml"
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return path


def test_zip_hybrid_preset_and_template_structure():
    assert DEFAULT_PRESET == ZIP_HYBRID_PRESET_NAME
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
    assert profile.cost_scaling_factor == pytest.approx(3.0)
    assert profile.inflation_radius_m == pytest.approx(0.34)

    params = nav2_param_template(profile)
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert glob["plugins"] == ["static_layer", "obstacle_layer", "inflation_layer"]
    assert glob["track_unknown_space"] is True
    assert glob["obstacle_layer"]["scan"]["topic"] == "/scan/local"
    assert glob["update_frequency"] == pytest.approx(1.0)


def test_virtual_polygon_palette_is_separate_from_costmap_lut():
    # ADR-074: canvas alias giờ dùng chung Virtual Distinct với preview.
    assert virtual_polygon_rgb(254) == virtual_distinct_rgb(254) == (225, 35, 160)
    assert virtual_polygon_rgb(253) == virtual_distinct_rgb(253) == (255, 120, 0)
    assert virtual_polygon_rgb(200) == virtual_distinct_rgb(200) == (255, 205, 60)
    assert virtual_polygon_rgb(50) == virtual_distinct_rgb(50) == (0, 215, 150)
    assert virtual_polygon_rgb(254) != costmap_byte_rgb(254)
    assert len(set(virtual_polygon_rgb(c) for c in (60, 120, 200, 253, 254))) == 5


def _rgb_to_lab(rgb: tuple[int, int, int]) -> tuple[float, float, float]:
    def linear(channel: int) -> float:
        value = channel / 255.0
        return ((value + 0.055) / 1.055) ** 2.4 if value > 0.04045 else value / 12.92

    red, green, blue = (linear(c) for c in rgb)
    x = (red * 0.4124 + green * 0.3576 + blue * 0.1805) / 0.95047
    y = red * 0.2126 + green * 0.7152 + blue * 0.0722
    z = (red * 0.0193 + green * 0.1192 + blue * 0.9505) / 1.08883

    def nonlinear(value: float) -> float:
        return value ** (1.0 / 3.0) if value > 0.008856 else 7.787 * value + 16.0 / 116.0

    x, y, z = nonlinear(x), nonlinear(y), nonlinear(z)
    return 116.0 * y - 16.0, 500.0 * (x - y), 200.0 * (y - z)


def _cie76(first: tuple[int, int, int], second: tuple[int, int, int]) -> float:
    return sum((a - b) ** 2 for a, b in zip(_rgb_to_lab(first), _rgb_to_lab(second))) ** 0.5


def test_virtual_distinct_palette_stays_far_from_rviz_and_anchors():
    anchors = (1, 50, 128, 200, 253, 254)
    assert [virtual_distinct_rgb(c) for c in anchors] == [
        (0, 170, 190), (0, 215, 150), (100, 230, 60),
        (255, 205, 60), (255, 120, 0), (225, 35, 160),
    ]
    rviz = [rviz_costmap_byte_rgb(i) for i in range(256)]
    for cost in range(1, 255):
        assert min(_cie76(virtual_distinct_rgb(cost), item) for item in rviz) >= 20.0
    assert min(
        _cie76(virtual_distinct_rgb(a), virtual_distinct_rgb(b))
        for index, a in enumerate(anchors) for b in anchors[index + 1:]
    ) >= 30.0
    assert virtual_distinct_rgb(253) != rviz_costmap_byte_rgb(253)
    assert virtual_distinct_rgb(50) != rviz_costmap_byte_rgb(253)


def test_source_masks_match_single_cost_builder_and_only_254_inflates():
    classes = np.full((80, 100), 0, dtype=np.uint8)
    classes[20:23, 10:35] = 2
    shapes = [
        VirtualShape("polygon", [(0.6, 3.0), (0.9, 3.0), (0.9, 3.3), (0.6, 3.3)],
                     cost=254),
        VirtualShape("polygon", [(1.4, 3.0), (1.7, 3.0), (1.7, 3.3), (1.4, 3.3)],
                     cost=200),
    ]
    params = costmap_preview.CostmapParams(
        inflation_radius_m=0.34, cost_scaling_factor=3.0, inscribed_radius_m=0.14,
    )
    grid, used, sources = costmap_preview.build_cost_grid_with_sources(
        classes, 0.05, shapes, params, include_virtual=True,
    )
    plain, plain_params = costmap_preview.build_cost_grid(
        classes, 0.05, shapes, params, include_virtual=True,
    )
    assert np.array_equal(grid, plain)
    assert used == plain_params
    assert sources.static_seed.any()
    assert sources.static_inflation.any()
    assert sources.virtual_raw.any()
    assert sources.virtual_seed.any()
    assert sources.virtual_inflation.any()
    assert np.any(sources.virtual_owner)
    assert np.any(sources.overlap)
    assert np.count_nonzero(sources.virtual_seed) < np.count_nonzero(sources.virtual_raw)
    # Chỉ polygon 254 mới tạo inflation ảo; 200 là overlay cố định.
    assert int((grid[sources.virtual_raw & ~sources.virtual_seed] == 200).sum()) > 0
    assert np.any(sources.virtual_inflation & ~sources.virtual_seed)
    assert not np.any((sources.virtual_raw & ~sources.virtual_seed)
                      & sources.virtual_inflation)


def test_static_254_wins_tie_over_virtual_254_so_wall_stays_rviz_purple():
    classes = np.full((80, 100), 0, dtype=np.uint8)
    classes[20:23, 10:35] = 2
    shape = VirtualShape(
        "polygon", [(0.5, 2.85), (1.1, 2.85), (1.1, 3.05), (0.5, 3.05)], cost=254,
    )
    params = costmap_preview.CostmapParams(
        inflation_radius_m=0.34, cost_scaling_factor=3.0, inscribed_radius_m=0.14,
    )
    grid, _, sources = costmap_preview.build_cost_grid_with_sources(
        classes, 0.05, [shape], params, include_virtual=True,
    )
    both = sources.static_seed & sources.virtual_raw
    assert both.any()
    assert np.all(grid[both] == 254)
    assert not np.any(sources.virtual_owner[both])
    assert sources.overlap[both].all()


def test_rviz_costmap_lut_matches_zip_source_mapping():
    assert rviz_costmap_byte_rgb(254) == (255, 0, 255)   # level 100 purple
    assert rviz_costmap_byte_rgb(253) == (0, 255, 255)   # level 99 cyan
    assert rviz_costmap_byte_rgb(200) == (196, 0, 59)    # level 77
    assert rviz_costmap_byte_rgb(1) == (2, 0, 253)
    assert rviz_costmap_byte_rgb(252) == (249, 0, 6)
    assert rviz_costmap_byte_rgb(255) == (112, 137, 134)
    assert costmap_byte_rgb(254) == (147, 45, 157)       # shared LUT vẫn không đổi


def test_normalize_working_map_thins_long_wall_but_keeps_guardrail():
    classes = np.full((160, 160), 0, dtype=np.uint8)
    classes[60:68, 20:140] = map_cleanup.OCCUPIED
    params = WorkingNormalizeParams(target_thickness_cm=3.0, max_reduction_pct=45.0)
    result = normalize_working_map(classes, 0.0125, params)
    assert result.accepted is True
    assert result.changed_cells > 0
    assert int((result.classes == map_cleanup.OCCUPIED).sum()) < int(
        (classes == map_cleanup.OCCUPIED).sum())


def test_gui_clean_removes_details_outside_map(qt_app, tmp_path):
    gray = np.full((60, 60), 185, dtype=np.uint8)
    gray[12:48, 8:36] = 255
    gray[2:6, 46:55] = 0
    map_path = _write_map(tmp_path, gray, 0.05, "outside")
    window = main_window.MainWindow(str(map_path))
    try:
        assert window.outside_check.isChecked() is True
        window.clean_map()
        classes = classes_from_canvas(window.view, window.map_config)
        assert int(classes[4, 50]) == map_cleanup.UNKNOWN
        assert "ngoài map:" in window.statusBar().currentMessage()
    finally:
        window.close()


def test_gui_normalize_uses_working_copy_thickness_controls(qt_app, tmp_path):
    gray = np.full((160, 160), 255, dtype=np.uint8)
    gray[60:68, 20:140] = 0
    map_path = _write_map(tmp_path, gray, 0.0125, "thick_wall")
    window = main_window.MainWindow(str(map_path))
    try:
        window.wall_thickness_spin.setValue(3.0)
        window.max_reduction_spin.setValue(45.0)
        before = int((classes_from_canvas(window.view, window.map_config) == 2).sum())
        button = next(
            button for button in window.findChildren(QPushButton)
            if button.text().startswith("CHUẨN HÓA 2D")
        )
        button.click()
        after = int((classes_from_canvas(window.view, window.map_config) == 2).sum())
        assert after < before
        assert "Đã chuẩn hóa 2D" in window.statusBar().currentMessage()
        assert window.view.resolution == pytest.approx(0.0125)
    finally:
        window.close()


def test_gui_preview_uses_only_rviz_palette(qt_app, tmp_path):
    gray = np.full((48, 48), 255, dtype=np.uint8)
    gray[20:28, 10:38] = 0
    map_path = _write_map(tmp_path, gray, 0.05, "preview_lut")
    window = main_window.MainWindow(str(map_path))
    dialog = None
    try:
        window.profile.preview_color_mode = PREVIEW_COLOR_MODE_RVIZ
        window.show_preview()
        dialog = window.preview_dialog
        assert dialog is not None
        assert not hasattr(dialog, "palette_combo")
        assert dialog.legend_label.isHidden()
        labels = [label.text() for label in dialog.findChildren(QLabel)]
        assert main_window.PREVIEW_PALETTE_LABEL in labels

        classes = classes_from_canvas(window.view, window.map_config)
        grid, _ = costmap_preview.build_preview_grid(
            classes,
            float(window.view.resolution),
            shapes=window.shapes.active_shapes(),
            params=window.profile.to_preview_params(),
            origin=window.view.origin,
            mode="Combined Costmap",
        )
        assert np.any(grid == 254)

        image = dialog.image_label.pixmap().toImage()
        pixels = {
            tuple(image.pixelColor(x, y).getRgb()[:3])
            for y in range(image.height()) for x in range(image.width())
        }
        assert rviz_costmap_byte_rgb(254) in pixels      # purple, khớp zip
        assert rviz_costmap_byte_rgb(253) in pixels      # cyan, khớp zip
        assert costmap_byte_rgb(254) not in pixels
        assert virtual_polygon_rgb(254) not in pixels
        assert "RViz costmap (khớp zip)" in window.statusBar().currentMessage()
    finally:
        if dialog is not None:
            dialog.close()
        window.close()


def test_gui_dual_preview_uses_distinct_virtual_palette_for_demo_profile(qt_app, tmp_path):
    gray = np.full((100, 100), 255, dtype=np.uint8)
    gray[20:60, 10:18] = 0
    map_path = _write_map(tmp_path, gray, 0.05, "dual_demo")
    forms_path = tmp_path / "dual_demo_virtual_forms.yaml"
    forms_path.write_text(
        "forms:\n"
        "  - 'POLYGON((), 2.0 1.0, 2.4 1.0, 2.4 1.4, 2.0 1.4) [COST:254] [ID:1]'\n",
        encoding="utf-8",
    )
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
    profile.preview_color_mode = PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
    write_profile(tmp_path / "dual_demo_costmap_profile.yaml", profile)

    window = main_window.MainWindow(str(map_path))
    dialog = None
    try:
        window.load_existing_profile()
        assert (window.profile.preview_color_mode
                == PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT)
        window.show_preview()
        dialog = window.preview_dialog
        assert dialog is not None
        assert not dialog.legend_label.isHidden()
        labels = [label.text() for label in dialog.findChildren(QLabel)]
        assert main_window.PREVIEW_PALETTE_DUAL_LABEL in labels

        image = dialog.image_label.pixmap().toImage()
        pixels = {
            tuple(image.pixelColor(x, y).getRgb()[:3])
            for y in range(image.height()) for x in range(image.width())
        }
        assert rviz_costmap_byte_rgb(254) in pixels
        assert virtual_distinct_rgb(254) in pixels
        assert (180, 72, 170) not in pixels  # màu canvas cũ, đã bỏ ở ADR-074
        assert "Static + Inflation (RViz)" in dialog.legend_label.text()
        assert "Lớp chi phí ảo + Inflation (Sherif Fathey)" in dialog.legend_label.text()
        assert "Virtual Distinct" in window.statusBar().currentMessage()
    finally:
        if dialog is not None:
            dialog.close()
        window.close()


def test_profile_preview_color_mode_roundtrip_and_legacy_default(tmp_path):
    legacy = tmp_path / "legacy_costmap_profile.yaml"
    legacy.write_text(
        "studio_version: 1\npreset_selected: Zip Hybrid (k=3.0, r=0.34)\n",
        encoding="utf-8",
    )
    # ADR-074: profile cũ không có khóa giờ vẫn dùng palette kép (virtual ≠ RViz).
    assert main_window.read_profile(legacy).preview_color_mode \
        == PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
    assert profile.preview_color_mode == PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
    profile.preview_color_mode = PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
    path = write_profile(tmp_path / "dual_costmap_profile.yaml", profile)
    assert main_window.read_profile(path).preview_color_mode \
        == PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
    profile.preview_color_mode = PREVIEW_COLOR_MODE_RVIZ
    legacy_mode_path = write_profile(tmp_path / "rviz_only_profile.yaml", profile)
    assert main_window.read_profile(legacy_mode_path).preview_color_mode \
        == PREVIEW_COLOR_MODE_RVIZ


def test_costmap_tab_has_independent_static_and_virtual_inflation_controls(qt_app, tmp_path):
    gray = np.full((80, 80), 255, dtype=np.uint8)
    gray[15:25, 10:20] = 0
    map_path = _write_map(tmp_path, gray, 0.05, "split_controls")
    window = main_window.MainWindow(str(map_path))
    try:
        groups = {group.title(): group for group in window.findChildren(QGroupBox)}
        static_title = "LỚP INFLATION TĨNH — SAU SLAM (RViz)"
        virtual_title = "LỚP CHI PHÍ ẢO + INFLATION — SHERIF FATHEY"
        assert static_title in groups
        assert virtual_title in groups
        assert len(groups[virtual_title].findChildren(QDoubleSpinBox)) == 2

        window.virtual_inflation_spin.setValue(0.21)
        window.virtual_scaling_spin.setValue(8.0)
        assert window.profile.virtual_inflation_radius_m == pytest.approx(0.21)
        assert window.profile.virtual_cost_scaling_factor == pytest.approx(8.0)
        assert window.profile.inflation_radius_m == pytest.approx(0.34)
        assert window.profile.cost_scaling_factor == pytest.approx(3.0)

        window.global_inflation_spin.setValue(0.55)
        window.scaling_spin.setValue(15.0)
        assert window.profile.virtual_inflation_radius_m == pytest.approx(0.21)
        assert window.profile.virtual_cost_scaling_factor == pytest.approx(8.0)
        assert window.profile.inflation_radius_m == pytest.approx(0.55)
        assert window.profile.cost_scaling_factor == pytest.approx(15.0)
    finally:
        window.close()


def test_static_and_virtual_inflation_masks_respond_only_to_own_params():
    classes = np.full((120, 160), 0, dtype=np.uint8)
    classes[15:18, 10:50] = map_cleanup.OCCUPIED
    shapes = [
        VirtualShape(
            "polygon", [(5.0, 3.5), (5.6, 3.5), (5.6, 4.1), (5.0, 4.1)], cost=254,
        )
    ]

    def counts(static_radius: float, virtual_radius: float) -> dict[str, int]:
        params = costmap_preview.CostmapParams(
            inscribed_radius_m=0.14,
            inflation_radius_m=static_radius,
            cost_scaling_factor=3.0,
            virtual_inflation_radius_m=virtual_radius,
            virtual_cost_scaling_factor=3.0,
        )
        _, _, sources = costmap_preview.build_cost_grid_with_sources(
            classes, 0.05, shapes, params, include_virtual=True,
        )
        return costmap_preview.source_mask_stats(sources)

    base = counts(0.34, 0.20)
    wider_virtual = counts(0.34, 0.60)
    wider_static = counts(0.55, 0.20)
    assert wider_virtual["virtual_inflation_cells"] > base["virtual_inflation_cells"]
    assert wider_virtual["static_inflation_cells"] == base["static_inflation_cells"]
    assert wider_static["static_inflation_cells"] > base["static_inflation_cells"]
    assert wider_static["virtual_inflation_cells"] == base["virtual_inflation_cells"]
