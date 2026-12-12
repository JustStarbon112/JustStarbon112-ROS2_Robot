"""Test mô hình hình học ảo: validate, ID, undo/redo, WKT, YAML roundtrip."""
import math

import pytest

from mecanum_robot.virtual_geometry import (
    VirtualGeometryError,
    VirtualGeometryStore,
    VirtualShape,
)


def test_validate_cost_and_geometry():
    with pytest.raises(VirtualGeometryError):
        VirtualShape("circle", [(0, 0)], cost=0, radius_m=0.2)
    with pytest.raises(VirtualGeometryError):
        VirtualShape("circle", [(0, 0)], cost=255, radius_m=0.2)
    with pytest.raises(VirtualGeometryError):
        VirtualShape("line", [(0, 0)], cost=254)
    with pytest.raises(VirtualGeometryError):
        VirtualShape("polygon", [(0, 0), (1, 0)], cost=254, closed=True)
    # Phase 2: polygon mở được hỗ trợ vì plugin C++ đã đọc THICKNESS.
    open_poly = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1)], cost=50, closed=False, thickness_m=0.05)
    assert open_poly.closed is False
    assert open_poly.thickness_m == pytest.approx(0.05)
    assert "[THICKNESS:0.05]" in open_poly.form()
    # Open polygon lặp điểm đầu để plugin C++ vẽ đủ cạnh cuối (outline kín).
    assert open_poly.form().startswith("POLYGON(0 0, 1 0, 1 1, 0 0)")


def test_store_ids_undo_redo():
    store = VirtualGeometryStore()
    a = store.add("circle", [(1, 2)], radius_m=0.3)
    b = store.add("line", [(0, 0), (1, 0)], cost=200)
    assert (a.id, b.id) == (1, 2)
    with pytest.raises(VirtualGeometryError):
        store.add("circle", [(0, 0)], radius_m=0.2, shape_id=1)
    store.update(1, radius_m=0.5)
    assert store.get(1).radius_m == pytest.approx(0.5)
    assert store.undo()
    assert store.get(1).radius_m == pytest.approx(0.3)
    assert store.redo()
    assert store.get(1).radius_m == pytest.approx(0.5)
    assert store.remove(2)
    assert store.undo() and len(store) == 2


def test_form_roundtrip_and_thickness_is_radius_semantics():
    store = VirtualGeometryStore()
    store.add("circle", [(0, 0)], cost=254, radius_m=0.3)
    store.add("line", [(-1, 0), (1, 0)], cost=200, thickness_m=0.08)
    store.add("polygon", [(0, 0), (1, 0), (1, 1)], cost=128, closed=True)
    forms = store.to_forms()
    assert forms[0] == "CIRCLE(0 0 0.3) [COST:254] [ID:1]"
    assert "THICKNESS:0.08" in forms[1]
    assert forms[2].startswith("POLYGON((")
    parsed = [VirtualShape.parse_form(form) for form in forms]
    assert [p.kind for p in parsed] == ["circle", "line", "polygon"]
    assert parsed[1].thickness_m == pytest.approx(0.08)


def test_legacy_open_polygon_is_read_as_outline_polygon():
    shape = VirtualShape.parse_form(
        "POLYGON(0 0, 1 0, 1 1) [COST:50] [THICKNESS:0.05] [ID:7]"
    )
    assert shape.kind == "polygon"
    assert shape.closed is False
    assert shape.cost == 50
    assert shape.thickness_m == pytest.approx(0.05)
    assert shape.source == "legacy_open_polygon"


def test_yaml_roundtrip(tmp_path):
    store = VirtualGeometryStore()
    store.add("circle", [(1.5, -2.25)], cost=253, radius_m=0.4, name="cột")
    store.add("polygon", [(0, 0), (1, 0), (1, 1)], cost=254, duration_s=12.5)
    path = store.to_yaml(tmp_path / "forms.yaml")
    loaded = VirtualGeometryStore.from_yaml(path)
    assert [s.form() for s in loaded.shapes] == [s.form() for s in store.shapes]
    assert loaded.get(2).duration_s == pytest.approx(12.5)


def test_duplicate_ids_rejected_on_import(tmp_path):
    path = tmp_path / "forms.yaml"
    path.write_text(
        "forms:\n"
        "  - 'CIRCLE(0 0 0.2) [COST:254] [ID:1]'\n"
        "  - 'CIRCLE(1 1 0.2) [COST:254] [ID:1]'\n",
        encoding="utf-8",
    )
    with pytest.raises(VirtualGeometryError):
        VirtualGeometryStore.from_yaml(path)


def test_area_and_empty_yaml():
    shape = VirtualShape("polygon", [(0, 0), (2, 0), (2, 3)], cost=254)
    assert shape.area_m2 == pytest.approx(3.0)
    text = VirtualGeometryStore().to_yaml_text()
    assert "forms: []" in text
