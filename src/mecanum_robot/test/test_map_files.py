"""Danh sách bản đồ chỉ gồm occupancy map thật — file form hình học ảo (ADR-051) không được lọt vào (lỗi 'image')."""
from pathlib import Path

from mecanum_robot.map_files import is_occupancy_map_yaml, list_occupancy_maps


def test_only_real_maps_listed(tmp_path):
    (tmp_path / "room.yaml").write_text("image: room.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n")
    (tmp_path / "room_virtual_forms.yaml").write_text("forms:\n  - 'CIRCLE(0 0 0.2) [COST:254] [ID:1]'\n")
    (tmp_path / "broken.yaml").write_text("image: [unclosed\n")
    (tmp_path / "notes.yaml").write_text("- a\n- b\n")
    (tmp_path / "room_route_graph.geojson").write_text("{}")
    assert [p.name for p in list_occupancy_maps(tmp_path)] == ["room.yaml"]
    assert not is_occupancy_map_yaml(tmp_path / "room_virtual_forms.yaml")
    assert not is_occupancy_map_yaml(tmp_path / "missing.yaml")


def test_derived_map_hidden_when_slam_base_missing(tmp_path):
    (tmp_path / "quan_map.yaml").write_text("image: quan_map.pgm\nresolution: 0.0125\norigin: [0, 0, 0]\n")
    (tmp_path / "quan_map.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    (tmp_path / "quan_map_normalized.yaml").write_text("image: quan_map_normalized.pgm\nresolution: 0.0125\norigin: [0, 0, 0]\n")
    (tmp_path / "orphan_normalized.yaml").write_text("image: orphan_normalized.pgm\nresolution: 0.0125\norigin: [0, 0, 0]\n")
    names = [p.name for p in list_occupancy_maps(tmp_path)]
    assert "quan_map.yaml" in names
    assert "quan_map_normalized.yaml" in names
    assert "orphan_normalized.yaml" not in names
    # require_slam_base=False keeps the orphan for low-level callers.
    all_names = [p.name for p in list_occupancy_maps(tmp_path, require_slam_base=False)]
    assert "orphan_normalized.yaml" in all_names


def test_deletion_stems_and_artifacts_cover_derived_files(tmp_path):
    from mecanum_robot.map_files import deletion_stems, map_artifact_paths, slam_base_stem

    assert slam_base_stem("quan_map_normalized_preclean") == "quan_map"
    assert slam_base_stem("quan_map_normalized_4x") == "quan_map"
    assert slam_base_stem("quan_map_normalized_4x_normalized_4x") == "quan_map"
    stems = deletion_stems("quan_map")
    assert stems[0] == "quan_map"
    for expected in ("quan_map_normalized_4x", "quan_map_normalized_4x_normalized_4x",
                     "quan_map_normalized", "quan_map_normalized_preclean", "quan_map_preclean", "quan_map_3d"):
        assert expected in stems
    # Deleting a derived map must not pull its SLAM base with it.
    assert deletion_stems("quan_map_normalized") == ["quan_map_normalized"]
    assert deletion_stems("quan_map_normalized_4x") == ["quan_map_normalized_4x"]

    (tmp_path / "quan_map.yaml").write_text("x")
    (tmp_path / "quan_map_virtual_forms.yaml").write_text("x")
    (tmp_path / "quan_map_normalized.yaml").write_text("x")
    (tmp_path / "quan_map_normalized_virtual_forms.yaml").write_text("x")
    paths = {p.name for p in map_artifact_paths("quan_map", tmp_path)}
    assert "quan_map.yaml" in paths
    assert "quan_map_virtual_forms.yaml" in paths


def test_normalized_4x_detected_and_double_hidden(tmp_path):
    (tmp_path / "room.yaml").write_text("image: room.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
    (tmp_path / "room_normalized_4x.yaml").write_text("image: room_normalized_4x.pgm\nresolution: 0.0125\norigin: [0,0,0]\n")
    (tmp_path / "room_normalized_4x_normalized_4x.yaml").write_text("image: x.pgm\nresolution: 0.003125\norigin: [0,0,0]\n")
    names = [p.name for p in list_occupancy_maps(tmp_path)]
    assert "room.yaml" in names
    assert "room_normalized_4x.yaml" in names
    # double-normalized vẫn là occupancy yaml hợp lệ, nhưng là dẫn xuất; nếu base còn thì hiện.
    # Quan trọng hơn: nó phải được nhận diện là derived để không bị xử lý như map gốc.
    from mecanum_robot.map_files import is_normalized_map_name, slam_base_stem
    assert is_normalized_map_name("room_normalized_4x")
    assert is_normalized_map_name("room_normalized_4x_normalized_4x")
    assert slam_base_stem("room_normalized_4x_normalized_4x") == "room"


def test_logical_map_selector_groups_derived_maps(tmp_path):
    from mecanum_robot.map_files import list_logical_maps
    (tmp_path / "room.yaml").write_text("image: room.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
    (tmp_path / "room_normalized_4x.yaml").write_text("image: room_normalized_4x.pgm\nresolution: 0.0125\norigin: [0,0,0]\n")
    (tmp_path / "room_normalized_4x_preclean.yaml").write_text("image: x.pgm\nresolution: 0.0125\norigin: [0,0,0]\n")
    (tmp_path / "room_normalized_4x_normalized_4x.yaml").write_text("image: x.pgm\nresolution: 0.003125\norigin: [0,0,0]\n")
    (tmp_path / "other.yaml").write_text("image: o.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
    entries = list_logical_maps(tmp_path)
    names = [e["name"] for e in entries]
    assert names == ["other", "room"]
    room = next(e for e in entries if e["name"] == "room")
    # ADR-061: bản normalized mới thắng _preclean; preclean chỉ là fallback cuối.
    assert room["stem"] == "room_normalized_4x"
    assert float(room["resolution"]) >= 0.01


def test_logical_selector_can_prefer_exact_saved_map(tmp_path):
    """Sau LƯU TẤT CẢ từ room_map.yaml phải chọn đúng bản vừa ghi.

    Nếu vẫn resolve theo priority mặc định, AMCL nạp bản _preclean cũ và RViz
    không thấy map đã chỉnh (repro 2026-11-24).
    """
    from mecanum_robot.map_files import list_logical_maps

    (tmp_path / "room.yaml").write_text("image: room.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
    (tmp_path / "room_normalized_4x.yaml").write_text(
        "image: room_normalized_4x.pgm\nresolution: 0.0125\norigin: [0,0,0]\n"
    )
    (tmp_path / "room_normalized_4x_preclean.yaml").write_text(
        "image: x.pgm\nresolution: 0.0125\norigin: [0,0,0]\n"
    )

    # ADR-061: mặc định đã chọn bản normalized người dùng vừa LƯU, không phải preclean.
    default_room = next(e for e in list_logical_maps(tmp_path) if e["name"] == "room")
    assert default_room["stem"] == "room_normalized_4x"

    exact_room = next(
        e for e in list_logical_maps(
            tmp_path, preferred_path=tmp_path / "room_normalized_4x.yaml"
        )
        if e["name"] == "room"
    )
    assert exact_room["stem"] == "room_normalized_4x"
    assert Path(exact_room["path"]).name == "room_normalized_4x.yaml"


def test_preclean_is_last_resort_only(tmp_path):
    """Khi đã có bản gốc/đã lưu, `_preclean` không được thắng."""
    from mecanum_robot.map_files import list_logical_maps

    (tmp_path / "room.yaml").write_text(
        "image: room.pgm\nresolution: 0.05\norigin: [0,0,0]\n", encoding="utf-8"
    )
    (tmp_path / "room_normalized_4x_preclean.yaml").write_text(
        "image: x.pgm\nresolution: 0.0125\norigin: [0,0,0]\n", encoding="utf-8"
    )
    room = next(e for e in list_logical_maps(tmp_path) if e["name"] == "room")
    assert room["stem"] == "room"
