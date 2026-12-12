from pathlib import Path

import yaml

from mecanum_robot.nav2_camera_3d import add_camera_3d_layers

PARAMS = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml").read_text())


def test_voxel_layer_inserted_before_inflation_and_lidar_kept():
    out = add_camera_3d_layers(PARAMS)
    local = out["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["plugins"] == ["obstacle_layer", "voxel_layer", "inflation_layer"]
    assert local["obstacle_layer"] == PARAMS["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]
    cam = local["voxel_layer"]["camera"]
    assert cam["topic"] == "/camera/points_3d" and cam["data_type"] == "PointCloud2"
    assert cam["min_obstacle_height"] > 0.0          # sàn không bị đánh dấu


def test_original_params_untouched_and_idempotent():
    before = yaml.safe_dump(PARAMS)
    once = add_camera_3d_layers(PARAMS)
    twice = add_camera_3d_layers(once)
    assert yaml.safe_dump(PARAMS) == before
    assert twice["local_costmap"]["local_costmap"]["ros__parameters"]["plugins"].count("voxel_layer") == 1


def test_global_static_3d_only_when_map_given():
    assert "static_layer_3d" not in add_camera_3d_layers(PARAMS)["global_costmap"]["global_costmap"]["ros__parameters"]
    g = add_camera_3d_layers(PARAMS, obstacles_map_topic="/map_3d_obstacles")["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["plugins"] == ["static_layer", "static_layer_3d", "inflation_layer"]  # ADR-048/050
    assert g["static_layer_3d"]["use_maximum"] is True


def test_find_map_3d_handles_normalized_map(tmp_path):
    from mecanum_robot.nav2_camera_3d import find_map_3d
    (tmp_path / "room_3d.yaml").write_text("image: room_3d.pgm\n")
    assert find_map_3d(str(tmp_path / "room_normalized.yaml")) == str(tmp_path / "room_3d.yaml")
    assert find_map_3d(str(tmp_path / "room.yaml")) == str(tmp_path / "room_3d.yaml")
    (tmp_path / "room_normalized_3d.yaml").write_text("image: x.pgm\n")
    assert find_map_3d(str(tmp_path / "room_normalized.yaml")) == str(tmp_path / "room_normalized_3d.yaml")
    assert find_map_3d(str(tmp_path / "other_normalized.yaml")) is None
    assert find_map_3d(None) is None


def test_global_costmap_sees_new_obstacles_adr041():
    """ADR-050: vật mới vào global CHỈ qua new_obstacles_layer (map_change đã xác nhận + định vị khớp map); scan thô chỉ local."""
    g = PARAMS["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["plugins"] == ["static_layer", "inflation_layer"]
    out = add_camera_3d_layers(PARAMS)["global_costmap"]["global_costmap"]["ros__parameters"]
    assert out["plugins"] == ["static_layer", "inflation_layer"]          # ADR-048: camera chỉ local


def test_yolo_eye_source_in_voxel_layer_adr041():
    """ADR-041: vật YOLO (/scene/obstacles) đánh dấu vào voxel local + global; xoá nhờ tia depth của nguồn camera."""
    out = add_camera_3d_layers(PARAMS)
    assert "voxel_layer" not in out["global_costmap"]["global_costmap"]["ros__parameters"]          # ADR-048
    for name in ("local_costmap",):
        vox = out[name][name]["ros__parameters"]["voxel_layer"]
        assert vox["observation_sources"].split() == ["camera", "yolo"]
        assert vox["yolo"]["topic"] == "/scene/obstacles" and vox["yolo"]["marking"] and not vox["yolo"]["clearing"]
        assert vox["camera"]["clearing"] is True
        assert vox["yolo"]["min_obstacle_height"] >= vox["camera"]["min_obstacle_height"]


def test_nav_speed_percent_person_only_slows_adr041_076():
    from mecanum_robot.control_logic import NAV_PERSON_HOLD_S, nav_speed_percent
    assert NAV_PERSON_HOLD_S == 3.5                             # ADR-076: Chịu 1 khung /scene 2 Hz trễ
    assert nav_speed_percent(100, 0.5, True) == 40.0            # có người ⇒ 40 %
    assert nav_speed_percent(30, 0.5, True) == 30.0             # đã chậm hơn ⇒ giữ (chỉ giảm)
    assert nav_speed_percent(100, 3.4, True) == 40.0            # ADR-076: vẫn còn trong hold
    assert nav_speed_percent(100, 3.6, True) == 100.0           # hết 3.5 s ⇒ trả lại
    assert nav_speed_percent(100, None, True) == 100.0
    assert nav_speed_percent(100, 0.1, False) == 100.0          # tắt (mặc định) ⇒ y hệt cũ
    assert nav_speed_percent(150, None, False) == 100.0



def test_new_obstacle_layer_and_slam_resume_adr048():
    from mecanum_robot.nav2_camera_3d import add_new_obstacle_layer
    g = add_new_obstacle_layer(PARAMS)["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["plugins"][:2] == ["static_layer", "new_obstacles_layer"]
    layer = g["new_obstacles_layer"]
    assert layer["map_topic"] == "/perception/new_obstacles_map" and layer["use_maximum"] and layer["subscribe_to_updates"]
    import importlib.util
    spec = importlib.util.spec_from_file_location("slam_launch", Path(__file__).resolve().parents[1] / "launch" / "slam.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.resume_parameters("", "") == {}
    assert mod.resume_parameters("/home/u/maps/quan", "1.0,2.0,0.5") == {
        "map_file_name": "/home/u/maps/quan", "map_start_pose": [1.0, 2.0, 0.5], "map_start_at_dock": False}
    import pytest
    with pytest.raises(ValueError):
        mod.resume_parameters("/home/u/maps/quan", "")
