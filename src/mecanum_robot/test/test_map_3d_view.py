"""ADR-029: bản đồ 3D hiển thị khi SLAM và khi AMCL + Nav2; lớp vật cản 3D trên bản đồ 2D."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]


def test_find_map_3d_bt_matches_normalized_map(tmp_path):
    from mecanum_robot.nav2_camera_3d import find_map_3d, find_map_3d_bt
    (tmp_path / "room_3d.bt").write_bytes(b"x")
    (tmp_path / "room_3d.yaml").write_text("image: room_3d.pgm\n")
    assert find_map_3d_bt(str(tmp_path / "room_normalized.yaml")) == str(tmp_path / "room_3d.bt")
    assert find_map_3d(str(tmp_path / "room_normalized.yaml")) == str(tmp_path / "room_3d.yaml")
    assert find_map_3d_bt(str(tmp_path / "other.yaml")) is None and find_map_3d_bt(None) is None


def test_octomap_view_mode_loads_file_and_does_not_listen_to_camera():
    path = PKG.parents[0] / "mecanum_ai" / "launch" / "octomap.launch.py"
    spec = importlib.util.spec_from_file_location("octomap_launch", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    params = mod.view_params("/maps/room_3d.bt")
    assert params["octomap_path"] == "/maps/room_3d.bt" and params["latch"] is True and params["frame_id"] == "map"
    text = path.read_text()
    assert '"/octomap_view/cloud_unused"' in text and '"/octomap_view/projected_unused"' in text   # không ghi đè map 3D Nav2
    assert 'DeclareLaunchArgument("map_file", default_value=""' in text                           # mặc định: chế độ SLAM cũ


def test_obstacles_3d_marker_covers_only_occupied_cells():
    from nav_msgs.msg import OccupancyGrid

    from mecanum_robot.costmap_visualizer import OBSTACLE_3D_RGBA, obstacles_3d_marker
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width, grid.info.height, grid.info.resolution = 10, 8, 0.05
    grid.info.origin.position.x, grid.info.origin.position.y = 1.0, 2.0
    grid.info.origin.orientation.w = 1.0
    data = np.zeros((8, 10), np.int8)
    data[3, 4] = 100                                      # một ô vật cản tại (1.20–1.25, 2.15–2.20)
    grid.data = data.ravel().tolist()
    m = obstacles_3d_marker(grid)
    pts = np.array([[p.x, p.y, p.z] for p in m.points])
    assert m.header.frame_id == "map" and len(pts) >= 6
    assert pts[:, 0].min() == pytest.approx(1.20, abs=1e-3) and pts[:, 0].max() == pytest.approx(1.25, abs=1e-3)
    assert pts[:, 1].min() == pytest.approx(2.15, abs=1e-3) and pts[:, 1].max() == pytest.approx(2.20, abs=1e-3)
    assert m.colors[0].a == pytest.approx(OBSTACLE_3D_RGBA[3])
    grid.data = [0] * 80
    assert obstacles_3d_marker(grid) is None             # không có vật cản 3D ⇒ không vẽ gì


@pytest.mark.parametrize("name", ["mecanum_nav2.rviz", "mecanum_mapping.rviz", "mecanum_robot_3d.rviz"])
def test_rviz_shows_3d_obstacle_layer(name):
    vm = yaml.safe_load((PKG / "rviz" / name).read_text())["Visualization Manager"]
    topics = {d.get("Topic", {}).get("Value") for d in vm["Displays"] if d.get("Enabled") and isinstance(d.get("Topic"), dict)}
    assert "/map_3d/visual_mesh" in topics


def test_dashboard_runs_view_with_amcl_and_stops_it():
    src = (PKG / "mecanum_robot" / "dashboard.py").read_text()
    assert "self._start_octomap_view(selected_map_path)" in src
    assert 'self._stop_launch("octomap_view")' in src
