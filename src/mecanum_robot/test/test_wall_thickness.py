"""Unit test cho đo độ dày tường có kiểm soát + phân loại nhiễu (yêu cầu 2026-11-22)."""
from __future__ import annotations

import numpy as np

from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN
from mecanum_robot.map_cleanup_v2 import CleanV2Params, preview_noise_components
from mecanum_robot.map_quality import ThicknessParams, wall_thickness_stats
from mecanum_robot.wall_thickness import ThicknessReductionParams, reduce_wall_thickness

RES = 0.0125  # map thật quan_map_normalized: 1.25 cm/px


def wall(height: int = 80, width_px: int = 7, vertical: bool = True) -> np.ndarray:
    grid = np.full((height, height), FREE, dtype=np.uint8)
    if vertical:
        grid[:, height // 2 - width_px // 2:height // 2 + width_px // 2 + 1] = OCCUPIED
    else:
        grid[height // 2 - width_px // 2:height // 2 + width_px // 2 + 1, :] = OCCUPIED
    return grid


def test_thickness_stats_reports_mean_median_max_p90_and_classifies_long_wall():
    stats = wall_thickness_stats(wall(), RES)
    assert stats["components"][0]["category"] == "long_wall"
    summary = stats["summary"]
    for key in ("long_wall_mean_m", "long_wall_median_m", "long_wall_p90_m", "long_wall_max_m"):
        assert key in summary
    assert 0 < summary["long_wall_mean_m"] <= 0.20
    assert summary["long_wall_median_m"] <= summary["long_wall_p90_m"] <= summary["long_wall_max_m"]


def test_small_solid_obstacle_is_not_a_long_wall():
    grid = np.full((80, 80), FREE, dtype=np.uint8)
    grid[35:45, 35:45] = OCCUPIED           # 10×10 ô đặc
    stats = wall_thickness_stats(grid, RES, ThicknessParams(small_area_m2=0.5))
    cat = stats["components"][0]["category"]
    assert cat in {"solid", "obstacle", "small_obstacle"}
    assert cat != "long_wall"


def test_thin_wall_is_preserved_when_target_is_thicker():
    grid = wall(width_px=3)
    result, report = reduce_wall_thickness(
        grid, RES,
        ThicknessReductionParams(target_thickness_m=0.20, min_wall_len_m=0.05),
    )
    assert report["cells_removed"] == 0
    assert report["topology_ok"]
    assert np.array_equal(result, grid)


def test_reduction_respects_budget_and_keeps_topology():
    grid = wall(width_px=9)
    budget = 20.0
    result, report = reduce_wall_thickness(
        grid, RES,
        ThicknessReductionParams(target_thickness_m=0.03, max_reduction_pct=budget,
                                 min_wall_len_m=0.05),
    )
    component = report["components"][0]
    original = int((grid == OCCUPIED).sum())
    assert component["cells_removed"] <= original * budget / 100.0 + 1
    assert report["topology_ok"] is True
    assert report["occupied_components_after"] == report["occupied_components_before"] == 1
    assert component["thickness_after_m"] <= component["thickness_before_m"]


def test_preserve_unknown_receives_unknown_not_free():
    grid = wall(width_px=11)
    centre = grid.shape[1] // 2
    grid[:, centre + 6:centre + 14] = UNKNOWN
    result, report = reduce_wall_thickness(
        grid, RES,
        ThicknessReductionParams(target_thickness_m=0.03, max_reduction_pct=60,
                                 min_wall_len_m=0.05, preserve_unknown=True),
    )
    assert report["components"][0]["cells_to_unknown"] > 0
    assert (result == UNKNOWN).sum() >= (grid == UNKNOWN).sum()


def test_noise_preview_distinguishes_noise_wall_and_solid():
    grid = np.full((80, 80), FREE, dtype=np.uint8)
    grid[:, 50:55] = OCCUPIED                 # tường mỏng dài — giữ
    grid[10:12, 10:12] = OCCUPIED             # đốm nhỏ — xoá
    grid[60:72, 60:72] = OCCUPIED             # khối đặc — giữ
    p = CleanV2Params(min_noise_area_cm2=10.0, small_obstacle_filter=True)
    preview = preview_noise_components(grid, RES, p)
    by_category = {c["category"]: c for c in preview["components"]}
    assert by_category["long_wall"]["decision"] == "keep"
    assert by_category["near_wall"]["decision"] == "keep"
    assert by_category["small_obstacle"]["decision"] == "remove"
    assert not np.array_equal(grid, np.where(preview["remove_mask"], FREE, grid))


def test_small_obstacle_filter_off_keeps_everything():
    grid = np.full((80, 80), FREE, dtype=np.uint8)
    grid[:, 50:55] = OCCUPIED
    grid[10:12, 10:12] = OCCUPIED
    preview = preview_noise_components(
        grid, RES, CleanV2Params(min_noise_area_cm2=10.0, small_obstacle_filter=False))
    assert preview["remove_count"] == 0
    assert all(c["decision"] == "keep" for c in preview["components"])


def test_new_params_are_serialisable_and_round_trip():
    p = CleanV2Params(target_wall_thickness_cm=4.5, max_wall_thickness_reduction_pct=42.0,
                      min_noise_area_cm2=150.0, small_obstacle_filter=False,
                      preserve_thin_walls=False, preserve_unknown=False,
                      preview_wall_thickness=False, preview_removed_components=False)
    data = p.as_dict()
    assert CleanV2Params(**data).as_dict() == data
    assert data["target_wall_thickness_cm"] == 4.5
    assert data["max_wall_thickness_reduction_pct"] == 42.0


def test_narrow_corridor_is_not_widened_by_thinning():
    grid = np.full((60, 60), FREE, dtype=np.uint8)
    grid[:, 20:29] = OCCUPIED
    grid[:, 33:42] = OCCUPIED
    result, report = reduce_wall_thickness(
        grid, RES,
        ThicknessReductionParams(target_thickness_m=0.03, max_reduction_pct=50,
                                 min_wall_len_m=0.05),
    )
    assert report["topology_ok"]
    # Khe hở 4 ô giữa hai tường vẫn nguyên vẹn, không bị "mở rộng giả".
    assert int((result[:, 29:33] == FREE).sum()) == 60 * 4
