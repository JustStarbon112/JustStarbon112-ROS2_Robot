"""ADR-051: vector hoá tường (thẳng, đều, không mất vật thật, không hở), bỏ vỏ ngoài drift, virtual layer vào Nav2 đúng thứ tự + cú pháp."""
from pathlib import Path

import cv2
import numpy as np
import yaml

from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN
from mecanum_robot.map_cleanup_v2 import CleanV2Params, clean_nav2_map_v2
from mecanum_robot.nav2_virtual import add_virtual_layer, forms_shape_count
from mecanum_robot.virtual_geometry import VirtualGeometryStore, VirtualShape
from mecanum_robot.wall_vectorize import trim_outer_shell, vectorize_walls, vectorize_walls_contour

RES = 0.0125
CFG = Path(__file__).resolve().parents[1] / "config"


def _jagged_room(n=200, seed=1):
    rng = np.random.default_rng(seed)
    c = np.full((n, n), UNKNOWN, np.uint8)
    c[20:180, 20:180] = FREE
    for i in range(20, 180):                         # tường răng cưa ±1 ô
        j = 20 + int(rng.integers(-1, 2))
        c[i, j - 2:j + 2] = OCCUPIED; c[i, 178 + int(rng.integers(-1, 2)) - 2:180 + 1] = OCCUPIED
        c[j - 2:j + 2, i] = OCCUPIED; c[178 + int(rng.integers(-1, 2)) - 2:181, i] = OCCUPIED
    c[100:104, 100:104] = OCCUPIED                   # vật nhỏ thật (5 cm) giữa phòng
    c[60:62, 150:152] = OCCUPIED
    return c


def _leaks(c):
    k = np.ones((3, 3), np.uint8)
    return int(((c == FREE) & cv2.dilate((c == UNKNOWN).astype(np.uint8), k).astype(bool)).sum())


def test_vectorize_straightens_without_losing_objects_or_leaking():
    c = _jagged_room()
    out, rep, lines = vectorize_walls(c, RES)
    assert rep["walls_vectorized"] >= 1 and lines
    assert (out[100:104, 100:104] == OCCUPIED).all()          # vật nhỏ thật giữ nguyên
    assert (out[60:62, 150:152] == OCCUPIED).all()
    assert _leaks(out) == 0
    col = out[40:160, 10:30] == OCCUPIED                      # tường trái: thẳng ⇒ mỗi hàng cùng cột
    starts = np.array([int(np.argmax(r)) for r in col if r.any()])
    raw = np.array([int(np.argmax(r)) for r in (c[40:160, 10:30] == OCCUPIED) if r.any()])
    dev = np.abs(starts - np.median(starts))
    assert (dev <= 1).mean() >= 0.9                           # ≥ 90 % hàng nằm trong ±1 ô (1.25 cm) của đường thẳng
    assert np.abs(np.diff(starts)).sum() < np.abs(np.diff(raw)).sum() / 2   # bớt răng cưa ít nhất một nửa


def test_trim_outer_shell_drops_drift_wall_keeps_boundary():
    c = np.full((120, 120), UNKNOWN, np.uint8)
    c[20:100, 20:100] = FREE
    c[18:102, 18:20] = c[18:102, 100:102] = OCCUPIED
    c[18:20, 18:102] = c[100:102, 18:102] = OCCUPIED
    c[18:102, 4:6] = OCCUPIED                               # vệt tường lặp do drift, ngoài 17 cm
    out, n = trim_outer_shell(c, RES, keep_m=0.08)
    assert n > 0 and not (out[18:102, 4:6] == OCCUPIED).any()
    assert (out[30:90, 18:20] == OCCUPIED).all() and _leaks(out) == 0


def test_v2_vectorized_is_deterministic_from_source():
    c = _jagged_room()
    a = clean_nav2_map_v2(c, RES, CleanV2Params())
    b = clean_nav2_map_v2(c, RES, CleanV2Params())
    assert np.array_equal(a.classes, b.classes)
    assert a.classes.shape == c.shape


def test_virtual_layer_inserted_after_static_and_before_inflation():
    params = yaml.safe_load((CFG / "nav2_params.yaml").read_text())
    out = add_virtual_layer(params, "/tmp/forms.yaml", local=True)
    g = out["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["plugins"].index("static_layer") < g["plugins"].index("virtual_layer") < g["plugins"].index("inflation_layer")
    assert g["virtual_layer"]["plugin"] == "nav2_virtual_layer::VirtualLayer"
    loc = out["local_costmap"]["local_costmap"]["ros__parameters"]["plugins"]
    assert loc.index("virtual_layer") < loc.index("inflation_layer")
    assert "virtual_layer" not in params["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"]   # không sửa gốc


def test_forms_use_upstream_polygon_syntax_and_roundtrip(tmp_path):
    store = VirtualGeometryStore()
    store.add("polygon", [(0, 0), (4, 0), (4, 3)], cost=254, closed=True)
    store.add("circle", [(5, -2)], cost=254, radius_m=1.5)
    path = store.to_yaml(tmp_path / "f.yaml")
    text = path.read_text()
    assert "POLYGON((), 0 0, 4 0, 4 3)" in text
    assert forms_shape_count(path) == 2
    back = VirtualGeometryStore.from_yaml(path)
    assert [s.closed for s in back.shapes if s.kind == "polygon"] == [True]
    legacy = VirtualShape.parse_form("POLYGON((0 0, 1 0, 1 1)) [COST:254] [ID:3]")
    assert legacy.closed and len(legacy.points) == 3


def test_contour_vectorizer_keeps_objects_and_uses_thin_straight_walls():
    c = _jagged_room()
    out, rep, lines = vectorize_walls_contour(c, RES)
    assert rep["method"] == "contour" and rep["walls_vectorized"] >= 1
    assert rep["thickness_m"] <= 0.0375 + 1e-9
    assert (out[100:104, 100:104] == OCCUPIED).all()
    assert (out[60:62, 150:152] == OCCUPIED).all()
    assert _leaks(out) == 0
