"""Phase 2: validation polygon/geometry cho VirtualShape và VirtualGeometryStore."""

from __future__ import annotations

import math

import pytest

from mecanum_robot.virtual_geometry import (
    VirtualGeometryError,
    VirtualGeometryStore,
    VirtualShape,
    validate_geometry,
)


def _errs(shape: VirtualShape):
    return [i for i in validate_geometry(shape) if i.severity == "error"]


def _codes(shape: VirtualShape):
    return {i.code for i in _errs(shape)}


def test_valid_polygon_passes():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1), (0, 1)], cost=200)
    assert _errs(shape) == []


def test_self_intersecting_polygon_rejected():
    shape = VirtualShape("polygon", [(0, 0), (2, 2), (0, 2), (2, 0)], cost=200)
    assert "SELF_INTERSECTION" in _codes(shape)
    with pytest.raises(VirtualGeometryError):
        VirtualGeometryStore().add("polygon", [(0, 0), (2, 2), (0, 2), (2, 0)], cost=200)


def test_too_few_vertices_rejected():
    with pytest.raises(VirtualGeometryError):
        VirtualShape("polygon", [(0, 0), (1, 0)], cost=200, closed=True)


def test_duplicate_points_rejected():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (1, 0), (0, 1)], cost=200)
    assert "DUPLICATE_POINT" in _codes(shape)


def test_zero_length_edge_rejected():
    shape = VirtualShape("polygon", [(0, 0), (1e-6, 0), (1, 1)], cost=200)
    codes = _codes(shape)
    assert "ZERO_LENGTH_EDGE" in codes or "DUPLICATE_POINT" in codes or "NEAR_ZERO_AREA" in codes


def test_near_zero_area_rejected():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (2, 0.00001)], cost=200)
    assert "NEAR_ZERO_AREA" in _codes(shape)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_nan_inf_rejected(bad):
    with pytest.raises(VirtualGeometryError):
        VirtualShape("polygon", [(0, 0), (1, 0), (bad, 1)], cost=200)


def test_unclosable_duplicate_endpoints_rejected():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1), (0, 0)], cost=200)
    codes = _codes(shape)
    assert "DUPLICATE_POINT" in codes or "UNCLOSABLE" in codes


def test_store_update_rejects_invalid_geometry():
    store = VirtualGeometryStore()
    shape = store.add("polygon", [(0, 0), (1, 0), (1, 1)], cost=200)
    with pytest.raises(VirtualGeometryError):
        store.update(shape.id, points=[(0, 0), (1, 1), (0, 1), (1, 0)])
    assert store.get(shape.id).points == shape.points


def test_to_forms_rejects_invalid_geometry():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1)], cost=200)
    store = VirtualGeometryStore([shape], strict=False)
    # bẻ cong hình trực tiếp để mô phỏng dữ liệu hỏng
    store._shapes[0] = VirtualShape.__new__(VirtualShape)
    object.__setattr__(store._shapes[0], "kind", "polygon")
    bad_pts = ((0.0, 0.0), (2.0, 2.0), (0.0, 2.0), (2.0, 0.0))
    object.__setattr__(store._shapes[0], "points", bad_pts)
    object.__setattr__(store._shapes[0], "cost", 200)
    object.__setattr__(store._shapes[0], "id", 1)
    object.__setattr__(store._shapes[0], "thickness_m", 0.0)
    object.__setattr__(store._shapes[0], "radius_m", 0.0)
    object.__setattr__(store._shapes[0], "closed", True)
    object.__setattr__(store._shapes[0], "duration_s", None)
    object.__setattr__(store._shapes[0], "visible", True)
    object.__setattr__(store._shapes[0], "enabled", True)
    object.__setattr__(store._shapes[0], "name", "")
    object.__setattr__(store._shapes[0], "source", "user")
    object.__setattr__(store._shapes[0], "group_id", "")
    with pytest.raises(VirtualGeometryError):
        store.to_forms()


def test_import_mixed_valid_invalid_shapes(tmp_path):
    path = tmp_path / "mixed.yaml"
    path.write_text(
        """
shapes:
  - id: 1
    kind: polygon
    points: [[0,0],[1,0],[1,1]]
    cost: 200
    closed: true
  - id: 2
    kind: polygon
    points: [[0,0],[2,2],[0,2],[2,0]]
    cost: 200
    closed: true
  - id: 3
    kind: circle
    points: [[2,2]]
    radius_m: 0.3
    cost: 128
""".strip(),
        encoding="utf-8",
    )
    store, report = VirtualGeometryStore.from_yaml_report(path)
    ids = sorted(s.id for s in store.shapes)
    assert ids == [1, 3]
    assert report
    assert any("2" in str(r.get("index")) or "tự giao cắt" in r.get("message", "") for r in report)


def test_validate_shape_reports_bounds_warning():
    shape = VirtualShape("circle", [(10, 10)], radius_m=0.2, cost=200)
    issues = validate_geometry(shape, bounds=(0, 0, 5, 5))
    assert any(i.code == "OUT_OF_BOUNDS" and i.severity == "warning" for i in issues)
