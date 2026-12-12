"""ADR-060: WKT sinh ra phải chạy đúng với nav2_virtual_layer upstream.

Plugin C++ có các hạn chế đã audit:
* ``LINESTRING`` chỉ lấy 2 điểm đầu;
* polygon mở đọc ``THICKNESS`` nhưng chỉ vẽ các đoạn liên tiếp, không tự nối
  điểm cuối về điểm đầu;
* ``line_thickness`` param chỉ áp dụng cho shape thêm qua service.

Bộ test này khoá các quy ước bù lại ở phía Python.
"""
import pytest

from mecanum_robot.virtual_geometry import (
    VirtualGeometryError,
    VirtualGeometryStore,
    VirtualShape,
    validate_shape,
)


def test_polyline_split_into_two_point_segments():
    store = VirtualGeometryStore()
    store.add("line", [(0, 0), (1, 0), (1, 1), (0, 1)], cost=200, thickness_m=0.03)
    forms = store.to_forms()
    assert len(forms) == 3
    import re
    for form in forms:
        body = re.match(r"^LINESTRING\((.*?)\)", form).group(1)
        assert len(body.split(",")) == 2
        assert "THICKNESS:0.03" in form
        assert "[COST:200]" in form
    # ID đoạn con không được trùng ID gốc hay ID nhau.
    ids = [int(form.split("[ID:")[1].split("]")[0]) for form in forms]
    assert len(ids) == len(set(ids))
    assert ids[0] == 1
    # Editor vẫn giữ một đối tượng logic 4 điểm.
    assert len(store.shapes[0].points) == 4


def test_filled_polygon_uses_native_plugin_form():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1)], cost=254)
    assert shape.form().startswith("POLYGON((), ")
    assert "THICKNESS" not in shape.form()
    assert shape.segments() == [tuple(shape.points)]


def test_open_polygon_form_includes_thickness_and_legacy_is_read():
    shape = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1)], closed=False, thickness_m=0.05, cost=50)
    form = shape.form()
    assert form.startswith("POLYGON(0 0, 1 0, 1 1, 0 0)")
    assert "[THICKNESS:0.05]" in form
    assert "[COST:50]" in form
    reparsed = VirtualShape.parse_form(form)
    assert len(reparsed.points) == 3
    assert reparsed.form() == form
    legacy = VirtualShape.parse_form(
        "POLYGON(0 0, 1 0, 1 1) [COST:50] [THICKNESS:0.05] [ID:7]"
    )
    assert legacy.kind == "polygon"
    assert legacy.closed is False
    assert legacy.source == "legacy_open_polygon"
    assert legacy.thickness_m == pytest.approx(0.05)


def test_cost_levels_are_not_treated_as_equal():
    lethal = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1)], cost=254)
    soft = VirtualShape("polygon", [(0, 0), (1, 0), (1, 1)], cost=200)
    assert "[COST:254]" in lethal.form()
    assert "[COST:200]" in soft.form()
    warn_254 = validate_shape(lethal)
    assert any("lethal" in w for w in warn_254)
    assert not any("lethal" in w for w in validate_shape(soft))


def test_self_intersecting_polygon_rejected():
    bowtie = VirtualShape("polygon", [(0, 0), (2, 2), (0, 2), (2, 0)], cost=254)
    with pytest.raises(VirtualGeometryError):
        validate_shape(bowtie)


def test_out_of_bounds_warning():
    shape = VirtualShape("circle", [(9, 9)], cost=200, radius_m=0.2)
    warns = validate_shape(shape, bounds=(0, 0, 5, 5))
    assert any("ngoài phạm vi map" in w for w in warns)


def test_yaml_sidecar_preserves_editor_metadata(tmp_path):
    import yaml

    store = VirtualGeometryStore()
    store.add("line", [(0, 0), (1, 0), (1, 1)], cost=200, thickness_m=0.03,
              name="corridor", source="user", group_id="g1")
    store.update(1, visible=False)
    text = store.to_yaml_text()
    assert "forms:" in text and "shapes:" in text
    assert "group_id: g1" in text
    assert "visible: false" in text
    data = yaml.safe_load(text)
    assert len(data["forms"]) == 2          # plugin thấy 2 đoạn
    assert len(data["shapes"]) == 1         # editor thấy 1 polyline
    target = tmp_path / "virtual_forms.yaml"
    store.to_yaml(target)
    restored = VirtualGeometryStore.from_yaml(target)
    assert restored.shapes[0].group_id == "g1"
    assert restored.shapes[0].enabled is True
    assert restored.shapes[0].visible is False
    assert len(restored.shapes[0].points) == 3


def test_disabled_shape_not_sent_to_plugin():
    store = VirtualGeometryStore()
    store.add("circle", [(0, 0)], cost=254, radius_m=0.2)
    store.add("circle", [(1, 1)], cost=200, radius_m=0.2)
    store.update(1, enabled=False)
    forms = store.to_forms()
    assert len(forms) == 1
    assert "[ID:2]" in forms[0]


def test_save_local_does_not_touch_runtime(monkeypatch):
    from mecanum_robot import nav2_virtual

    monkeypatch.setattr(nav2_virtual, "publish_forms", lambda *a: "/tmp/forms.yaml")

    def forbidden(*_a, **_kw):
        raise AssertionError("Save Local không được gọi ROS service")

    monkeypatch.setattr(nav2_virtual.subprocess, "run", forbidden)
    ok, message = nav2_virtual.save_local("/tmp/forms.yaml", "/tmp/map.yaml")
    assert ok and "Có hiệu lực khi bật lại AMCL/Nav2" in message


def test_publish_forms_remembers_costmap_profile(tmp_path, monkeypatch):
    import json

    from mecanum_robot import nav2_virtual

    forms = tmp_path / "room_virtual_forms.yaml"
    forms.write_text("Shapes: []\n", encoding="utf-8")
    profile = tmp_path / "room_costmap_profile.yaml"
    profile.write_text("preset_selected: Custom\n", encoding="utf-8")
    monkeypatch.setattr(nav2_virtual, "STABLE_FORMS", tmp_path / "stable_forms.yaml")
    monkeypatch.setattr(nav2_virtual, "META_PATH", tmp_path / "meta.json")

    nav2_virtual.publish_forms(forms, tmp_path / "room.yaml", profile)
    meta = json.loads((tmp_path / "meta.json").read_text(encoding="utf-8"))
    assert meta["costmap_profile"] == str(profile.resolve())
    assert nav2_virtual.preferred_costmap_profile_path() == profile.resolve()


def test_remember_last_saved_does_not_touch_runtime_meta(tmp_path, monkeypatch):
    """ADR-115: Save/backup chỉ ghi con trỏ editor, không đổi meta runtime."""
    import json

    from mecanum_robot import nav2_virtual

    meta = tmp_path / "virtual_layer_meta.json"
    meta.write_text(json.dumps({"map_yaml": str(tmp_path / "old.yaml")}), encoding="utf-8")
    before = meta.read_text(encoding="utf-8")
    monkeypatch.setattr(nav2_virtual, "META_PATH", meta)
    forms = tmp_path / "virtual_layer_forms.yaml"
    forms.write_text("Shapes: []\n", encoding="utf-8")
    profile = tmp_path / "nav2_cost_profiles.yaml"
    profile.write_text("preset_selected: Custom\n", encoding="utf-8")
    pointer = tmp_path / "sas_last_saved.json"
    nav2_virtual.remember_last_saved_map(tmp_path / "new.yaml", forms, profile, path=pointer)
    assert meta.read_text(encoding="utf-8") == before       # runtime untouched
    data = json.loads(pointer.read_text(encoding="utf-8"))
    assert data["map_yaml"] == str((tmp_path / "new.yaml").resolve())
    assert data["forms"] == str(forms.resolve())
    assert data["costmap_profile"] == str(profile.resolve())
    assert "saved_at" in data
    assert not pointer.with_name(pointer.name + ".tmp").exists()


def test_remember_last_saved_preserves_unknown_keys_and_atomic(tmp_path):
    import json

    from mecanum_robot import nav2_virtual
    pointer = tmp_path / "sas_last_saved.json"
    pointer.write_text('{"keep": "me", "map_yaml": "/tmp/a.yaml"}', encoding="utf-8")
    nav2_virtual.remember_last_saved_map("/tmp/b.yaml", path=pointer)
    data = json.loads(pointer.read_text(encoding="utf-8"))
    assert data["keep"] == "me" and data["map_yaml"] == "/tmp/b.yaml"


def _write_saved_map(root, name="room_pre_nav_20261203_030612"):
    from pathlib import Path
    child = Path(root) / name
    child.mkdir(parents=True)
    (child / "map.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    (child / "map.yaml").write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n", encoding="utf-8")
    (child / "map_manifest.json").write_text("{}", encoding="utf-8")
    return child / "map.yaml"


def test_preferred_saved_map_prefers_last_saved_pointer(tmp_path, monkeypatch):
    from mecanum_robot import nav2_virtual
    from mecanum_robot.dashboard import Dashboard

    maps = tmp_path / "maps"
    maps.mkdir()
    runtime = _write_saved_map(maps, "room_pre_nav_20261201")
    saved = _write_saved_map(maps, "room_pre_nav_20261202")
    # Ensure saved is newer than runtime for migration tests.
    import os
    os.utime(runtime, (1, 1))
    os.utime(saved, (2, 2))
    monkeypatch.setattr(nav2_virtual, "META_PATH", tmp_path / "meta.json")
    (tmp_path / "meta.json").write_text(
        '{"map_yaml": "' + str(runtime) + '"}', encoding="utf-8")
    pointer = tmp_path / "sas_last_saved.json"
    pointer.write_text('{"map_yaml": "' + str(saved) + '"}', encoding="utf-8")
    monkeypatch.setattr(nav2_virtual, "sas_last_saved_path", lambda path=None: pointer)
    dummy = type("D", (), {"_map_directory": lambda self: maps})()
    assert Dashboard._preferred_saved_map_path(dummy) == saved.resolve()


def test_preferred_saved_map_migrates_newest_pre_nav(tmp_path, monkeypatch):
    import os

    from mecanum_robot import nav2_virtual
    from mecanum_robot.dashboard import Dashboard

    maps = tmp_path / "maps"
    maps.mkdir()
    runtime = _write_saved_map(maps, "room_pre_nav_20261201")
    saved = _write_saved_map(maps, "room_pre_nav_20261202")
    os.utime(runtime, (1, 1))
    os.utime(saved, (2, 2))
    monkeypatch.setattr(nav2_virtual, "META_PATH", tmp_path / "meta.json")
    (tmp_path / "meta.json").write_text(
        '{"map_yaml": "' + str(runtime) + '"}', encoding="utf-8")
    pointer = tmp_path / "sas_last_saved.json"
    pointer.write_text("{}", encoding="utf-8")
    monkeypatch.setattr(nav2_virtual, "sas_last_saved_path", lambda path=None: pointer)
    dummy = type("D", (), {"_map_directory": lambda self: maps})()
    assert Dashboard._preferred_saved_map_path(dummy) == saved.resolve()


def test_apply_without_service_reports_not_applied(monkeypatch):
    from mecanum_robot import nav2_virtual

    monkeypatch.setattr(nav2_virtual, "publish_forms", lambda *a: "/tmp/forms.yaml")
    monkeypatch.setattr(nav2_virtual, "runtime_services", lambda *_a: [])

    def forbidden(*_a, **_kw):
        raise AssertionError("Không có service thì không được gọi reload")

    monkeypatch.setattr(nav2_virtual, "reload_services", forbidden)
    ok, message = nav2_virtual.apply_virtual_layer("/tmp/forms.yaml", "/tmp/map.yaml")
    assert not ok
    assert "chưa áp dụng lên Nav2 runtime" in message
