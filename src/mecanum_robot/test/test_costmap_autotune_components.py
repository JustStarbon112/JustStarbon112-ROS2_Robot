"""ADR-061: autotune không được coi ô free nhiễu ly lạc là cổ chai."""

import numpy as np

from mecanum_robot.costmap_autotune import analyze_map
from mecanum_robot.map_cleanup import FREE, OCCUPIED


FOOTPRINT = ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))


def _corridor_with_isolated_free_pixel() -> np.ndarray:
    grid = np.full((60, 120), OCCUPIED, dtype=np.uint8)
    # Hành lang 17 ô × 0.05 m = 0.85 m, bán kính thông hành ~0.40 m.
    grid[22:39, 5:115] = FREE
    # Một ô free cô lập: clearance 1 ô = 0.05 m (false positive cũ).
    grid[50, 100] = FREE
    return grid


def test_isolated_free_pixel_does_not_block_geometry():
    profile = analyze_map(_corridor_with_isolated_free_pixel(), 0.05, FOOTPRINT)
    assert profile.free_components >= 2
    # Largest component là hành lang, không phải ô nhiễu.
    assert profile.largest_free_area_m2 > 0.3
    assert profile.min_half_width_m > profile.inscribed_radius_m
    assert profile.geometry_blocked is False
    assert profile.feasible_geometry is True


def test_real_narrow_corridor_still_reported():
    grid = np.full((60, 120), OCCUPIED, dtype=np.uint8)
    # Hành lang 3 ô × 0.05 m = 0.15 m ⇒ bán kính ~0.05 m < inscribed 0.14 m.
    grid[28:31, 5:115] = FREE
    profile = analyze_map(grid, 0.05, FOOTPRINT)
    assert profile.free_components == 1
    assert profile.min_half_width_m < profile.inscribed_radius_m
    assert profile.geometry_blocked is True
