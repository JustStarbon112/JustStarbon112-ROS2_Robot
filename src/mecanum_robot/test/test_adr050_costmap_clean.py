"""ADR-050: costmap gọn kiểu Nav2, Nav2 đi tiến, SLAM chống chồng map, làm sạch map (gộp tường đôi, tường đều, không hở)."""
from pathlib import Path

import cv2
import numpy as np
import yaml

from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN, costmap_levels_from_classes, nav2_ready_clean, uniform_walls

CFG = Path(__file__).resolve().parents[1] / "config"


def _room_with_double_wall(n=60):
    c = np.full((n, n), UNKNOWN, np.uint8)
    c[5:55, 5:55] = FREE
    c[5:55, 5] = c[5:55, 54] = c[5, 5:55] = c[54, 5:55] = OCCUPIED
    c[5:55, 7] = OCCUPIED                                   # vệt tường thứ hai cách 1 ô (SLAM chồng/lag)
    c[30, 30] = OCCUPIED                                    # đốm nhiễu
    return c


def _leaks(c):
    k = np.ones((3, 3), np.uint8)
    return int(((c == FREE) & cv2.dilate((c == UNKNOWN).astype(np.uint8), k).astype(bool)).sum())


def test_uniform_walls_merges_double_wall_without_leaks():
    c = _room_with_double_wall()
    out, rep = uniform_walls(c, 0.05)
    assert rep["merged_cells"] > 0
    assert (out[20:40, 5:9] == OCCUPIED).sum(axis=1).max() <= 2  # hai vệt + khe ⇒ một tường mảnh
    assert _leaks(out) == 0


def test_nav2_ready_clean_removes_speck_and_keeps_room_sealed():
    out, rep = nav2_ready_clean(_room_with_double_wall(), 0.05)
    assert out[30, 30] == FREE
    assert _leaks(out) == 0
    assert "uniform_walls" in rep


def test_costmap_levels_flip_to_occupancy_grid_order():
    c = np.array([[OCCUPIED, FREE], [UNKNOWN, FREE]], np.uint8)
    lv = costmap_levels_from_classes(c)
    assert lv[1, 0] == 100 and lv[0, 0] == -1 and lv[0, 1] == 0


def test_nav2_params_adr050():
    p = yaml.safe_load((CFG / "nav2_params.yaml").read_text())
    g = p["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["plugins"] == ["static_layer", "inflation_layer"]          # scan không vào global
    for name in ("local_costmap", "global_costmap"):
        inf = p[name][name]["ros__parameters"]["inflation_layer"]
        assert inf["inflation_radius"] == 0.34 and inf["cost_scaling_factor"] == 10.0
    fp = p["controller_server"]["ros__parameters"]["FollowPath"]
    assert fp["ObstaclesCritic"]["inflation_radius"] == 0.34
    assert fp["PreferForwardCritic"]["enabled"] is True
    assert fp["PathAngleCritic"]["forward_preference"] is True
    assert -0.1 <= fp["vx_min"] < 0
    assert p["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]["observation_persistence"] == 0.0


def test_slam_params_adr050():
    s = yaml.safe_load((CFG / "slam_toolbox.yaml").read_text())["slam_toolbox"]["ros__parameters"]
    assert s["minimum_travel_distance"] >= 0.1 and s["minimum_travel_heading"] >= 0.1
    assert s["transform_timeout"] >= 0.5
