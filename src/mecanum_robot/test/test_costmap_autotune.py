import numpy as np
import pytest

from mecanum_robot.costmap_autotune import analyze_map, recommend_params

FP = ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))


def _room(width_cells=80, wall=2):
    g = np.zeros((width_cells, width_cells), dtype=np.uint8)
    g[0, :] = wall
    g[-1, :] = wall
    g[:, 0] = wall
    g[:, -1] = wall
    return g


def test_wide_room_feasible():
    g = _room()
    prof = analyze_map(g, 0.05, FP)
    rec = recommend_params(prof, {})
    assert prof.feasible_geometry is True
    assert rec["feasible"] is True
    assert rec["geometry_blocked"] is False
    assert "Giống tác giả" in rec
    assert rec["Gọn (mặc định)"].inscribed_radius_m == 0.14


def _corridor(width_cells):
    g = np.ones((40, 40), dtype=np.uint8) * 2
    half = width_cells // 2
    g[5:35, 20 - half:20 - half + width_cells] = 0
    return g, 0.05

def test_narrow_corridor_blocked():
    g, res = _corridor(3)
    prof = analyze_map(g, res, FP)
    rec = recommend_params(prof, {})
    assert prof.geometry_blocked is True
    assert rec["feasible"] is False
    assert rec["geometry_blocked"] is True
    assert prof.inscribed_radius_m == 0.14
    assert rec["Gọn (mặc định)"].inscribed_radius_m == 0.14


def test_tight_corridor_warns():
    g, res = _corridor(5)
    prof = analyze_map(g, res, FP)
    assert any("TIGHT" in w or "sát" in w for w in prof.warnings)


def test_deterministic():
    g = _room()
    p1 = analyze_map(g, 0.05, FP)
    p2 = analyze_map(g, 0.05, FP)
    r1 = recommend_params(p1, {})
    r2 = recommend_params(p2, {})
    assert r1["Gọn (mặc định)"].inflation_radius_m == r2["Gọn (mặc định)"].inflation_radius_m
    assert r1["Gọn (mặc định)"].cost_scaling_factor == r2["Gọn (mặc định)"].cost_scaling_factor


def test_constants_present():
    g = _room()
    prof = analyze_map(g, 0.05, FP)
    assert prof.constants["C_CENTER_MAX"] == 80
    assert prof.constants["MARGIN"] == 0.03
