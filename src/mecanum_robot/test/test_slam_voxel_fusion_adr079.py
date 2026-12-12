"""ADR-079 — gộp vật cản 3D camera+LiDAR vào map SLAM: opt-in, map mới, LiDAR/IMU xác nhận."""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "mecanum_ai"))

from mecanum_ai.map_change import yaw_matrix  # noqa: E402
from mecanum_ai.slam_voxel_fusion import (  # noqa: E402
    SlamVoxelFusion, SlamVoxelParams, grid_key,
)


def _fusion(size: int = 40, res: float = 0.05) -> SlamVoxelFusion:
    origin = (-size * res / 2, -size * res / 2)
    data = np.zeros((size, size), dtype=np.int8)
    return SlamVoxelFusion(data, size, size, res, origin, SlamVoxelParams())


def _cloud(point=(0.0, 0.0, 0.30)) -> np.ndarray:
    return np.asarray([point], dtype=np.float64)


def _lidar_hit(fusion: SlamVoxelFusion) -> None:
    """Một tia LiDAR từ (-0.5, 0) đập đúng ô (0, 0)."""
    T = yaw_matrix(-0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    fusion.add_scan([0.5], 0.0, 0.0, 0.05, 4.0, T)


def test_adr079_lidar_and_camera_confirm_new_2d_cell():
    fusion = _fusion()
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    camera_xy = np.array([-0.5, 0.0])

    fusion.add_cloud(_cloud(), T, camera_xy=camera_xy)
    assert fusion.confirmed().sum() == 0          # 1 khung camera chưa đủ (0.7 < 1.5)

    _lidar_hit(fusion)
    fusion.add_cloud(_cloud(), T, camera_xy=camera_xy)
    conf = fusion.confirmed()
    assert conf.sum() >= 1                        # 0.9 LiDAR + 1.4 camera ≥ 1.5
    r, c = fusion.filter.cells(np.array([[0.0, 0.0]]))
    assert int(conf[r[0], c[0]]) == 1
    assert int(fusion.fused_data()[r[0], c[0]]) == 100
    assert fusion.stats()["added_cells"] >= 1


def test_adr079_camera_three_frames_confirm_without_decay():
    fusion = _fusion()
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    camera_xy = np.array([-0.5, 0.0])
    for _ in range(2):
        fusion.add_cloud(_cloud(), T, camera_xy=camera_xy)
    assert fusion.confirmed().sum() == 0          # 1.4 vẫn chưa đủ
    fusion.add_cloud(_cloud(), T, camera_xy=camera_xy)
    assert fusion.confirmed().sum() >= 1          # 2.1, decay=0 trong phiên SLAM


def test_adr079_z_band_filters_points_outside_low_obstacles():
    fusion = _fusion()
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    fusion.add_cloud(np.asarray([[0.0, 0.0, 0.02]]), T)   # sàn
    fusion.add_cloud(np.asarray([[0.0, 0.0, 1.80]]), T)   # trần/tường cao
    assert np.abs(fusion.filter.camera).sum() == 0.0
    assert fusion.confirmed().sum() == 0
    assert SlamVoxelParams().change.decay == 0.0


def test_adr079_person_never_baked_into_saved_map():
    fusion = _fusion()
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    camera_xy = np.array([-0.5, 0.0])
    _lidar_hit(fusion)
    fusion.add_cloud(_cloud(), T, camera_xy=camera_xy)
    assert fusion.confirmed().sum() >= 1

    fusion.clear_person_mask()
    fusion.mask_person(np.array([[0.0, 0.0]]))
    assert fusion.confirmed().sum() == 0
    assert fusion.stats()["blocked_cells"] >= 1
    assert (fusion.fused_data() == 100).sum() == 0


def test_adr079_map_update_keeps_evidence_on_same_grid_and_resets_on_new_grid():
    fusion = _fusion()
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    _lidar_hit(fusion)
    fusion.add_cloud(_cloud(), T, camera_xy=np.array([-0.5, 0.0]))
    assert fusion.confirmed().sum() >= 1

    data = np.zeros((40, 40), dtype=np.int8)
    fusion.update_map(data, 40, 40, 0.05, (-1.0, -1.0))
    assert fusion.confirmed().sum() >= 1           # SLAM cập nhật map: vẫn giữ bằng chứng

    big = np.zeros((80, 80), dtype=np.int8)
    fusion.update_map(big, 80, 80, 0.05, (-2.0, -2.0))
    assert fusion.key == grid_key(80, 80, 0.05, (-2.0, -2.0))
    assert fusion.confirmed().sum() == 0           # đổi khung ⇒ reset, không chồng map cũ


def test_adr079_opt_in_flag_and_new_map_file_are_wired():
    camera_launch = (REPO / "src/mecanum_ai/launch/camera_3d.launch.py").read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument("slam_voxel", default_value="false"' in camera_launch
    assert "mecanum_ai.slam_voxel_fusion_node" in camera_launch
    assert "__node:=slam_voxel" in camera_launch

    cfg = yaml.safe_load((REPO / "src/mecanum_ai/config/slam_voxel.yaml").read_text(encoding="utf-8"))
    params = cfg["slam_voxel"]["ros__parameters"]
    assert params["decay"] == 0.0
    assert params["imu_weighting_enabled"] is True
    assert params["confirm"] == 1.5

    dashboard = (REPO / "src/mecanum_robot/mecanum_robot/dashboard.py").read_text(encoding="utf-8")
    assert "slam_voxel_check" not in dashboard
    assert "return self._slam_voxel_supported()" in dashboard
    assert '"-t", "/slam/voxel_projected_map"' in dashboard
    assert 'return target + "_voxel"' in dashboard

    launcher = (REPO / "run_robot.sh").read_text(encoding="utf-8")
    assert "--slam-voxel) SLAM_VOXEL=1" in launcher
    assert "MECANUM_SLAM_VOXEL=$SLAM_VOXEL" in launcher

    pkg_app = (REPO / "src/mecanum_robot/mecanum_robot/app.py").read_text(encoding="utf-8")
    assert 'token == "--slam-voxel"' in pkg_app
    assert "slam_voxel:={slam_voxel}" in pkg_app

    root_app = REPO / "app.py"
    spec = importlib.util.spec_from_file_location("mecanum_root_app_adr079", root_app)
    root_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(root_mod)
    argv = ["--check", "--slam-voxel", "--lite"]
    assert root_mod._parse_slam_voxel_arg(argv) is True
    assert argv == ["--check", "--lite"]


def test_adr080_voxel_grid_keeps_real_3d_shape_and_footprint():
    from mecanum_ai.map_change import ChangeParams

    # Tắt ray-clear để test thuần hình học: hộp 0.40 × 0.30 × 0.25 m.
    params = SlamVoxelParams(
        change=ChangeParams(clear=0.0, w_depth=0.7, w_lidar=0.9, confirm=1.5,
                            max_range_m=4.0, wall_margin=0, min_match=0.0, decay=0.0)
    )
    origin = (-1.0, -1.0)
    data = np.zeros((40, 40), dtype=np.int8)
    fusion = SlamVoxelFusion(data, 40, 40, 0.05, origin, params)
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    # Đặt điểm ở TÂM ô để tránh lỗi floor() tại ranh giới nhị phân (0.9/0.05 = 17.999…).
    xs = np.arange(-0.175, 0.2251, 0.05)
    ys = np.arange(-0.125, 0.1751, 0.05)
    zs = np.arange(0.125, 0.2751, 0.05)
    box = np.asarray([[x, y, z] for x in xs for y in ys for z in zs], dtype=np.float64)
    for _ in range(3):
        fusion.add_cloud(box, T, camera_xy=np.array([0.8, 0.0]))
    cloud = fusion.cloud_points_map()
    assert cloud.shape[1] == 3 and len(cloud) > 0
    extent_x = float(cloud[:, 0].max() - cloud[:, 0].min())
    extent_y = float(cloud[:, 1].max() - cloud[:, 1].min())
    assert abs(extent_x - 0.40) <= 0.06       # footprint đúng kích thước, không dilation
    assert abs(extent_y - 0.30) <= 0.06
    z_bins = np.unique(np.round(cloud[:, 2], 3))
    assert np.all(np.isin(z_bins, [0.125, 0.175, 0.225, 0.275]))  # z theo bin thật
    assert z_bins.max() <= 0.30 - 0.05 / 2 + 1e-6                  # không cao quá 0.25 m
    assert (fusion.fused_data() == 100).sum() == len(xs) * len(ys)


def test_adr080_person_mask_blocks_every_height_bin():
    from mecanum_ai.map_change import ChangeParams

    params = SlamVoxelParams(
        change=ChangeParams(clear=0.0, w_depth=0.7, confirm=1.5, max_range_m=4.0,
                            wall_margin=0, min_match=0.0, decay=0.0)
    )
    fusion = SlamVoxelFusion(np.zeros((40, 40), dtype=np.int8), 40, 40, 0.05, (-1.0, -1.0), params)
    T = yaw_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    for _ in range(3):
        fusion.add_cloud(np.asarray([[0.0, 0.0, 0.25]]), T, camera_xy=np.array([-0.5, 0.0]))
    assert fusion.cloud_points_map().shape[0] >= 1
    fusion.clear_person_mask()
    fusion.mask_person(np.array([[0.0, 0.0]]))
    assert fusion.cloud_points_map().shape[0] == 0
    assert not fusion.voxel_confirmed().any()
    assert (fusion.fused_data() == 100).sum() == 0


def test_adr080_config_and_launcher_flags_are_wired():
    cfg = yaml.safe_load((REPO / "src/mecanum_ai/config/slam_voxel.yaml").read_text(encoding="utf-8"))
    params = cfg["slam_voxel"]["ros__parameters"]
    assert params["z_resolution_m"] == 0.05
    assert params["z_voxels"] == 12
    assert params["lidar_z_m"] == 0.20
    assert params["cloud_max_range_m"] == 2.0
    assert params["publish_confirmed_cloud"] is True

    node = (REPO / "src/mecanum_ai/mecanum_ai/slam_voxel_fusion_node.py").read_text(encoding="utf-8")
    assert '"/slam/voxel_projected_cloud"' in node
    assert "def publish_cloud" in node
    assert 'make_cloud(points, "base_link", stamp)' in node

    nav_launch = (REPO / "src/mecanum_robot/launch/navigation.launch.py").read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument(\n        "voxel_global", default_value="false"' in nav_launch
    assert "add_global_voxel_layer(params)" in nav_launch

    dashboard = (REPO / "src/mecanum_robot/mecanum_robot/dashboard.py").read_text(encoding="utf-8")
    assert "global_voxel_check" not in dashboard
    assert "return self._global_voxel_supported()" in dashboard
    assert 'args.append("voxel_global:=true")' in dashboard

    launcher = (REPO / "run_robot.sh").read_text(encoding="utf-8")
    assert "--voxel-global) VOXEL_GLOBAL=1" in launcher
    assert "--voxel-global cần --slam-voxel" in launcher
    assert "MECANUM_NAV_GLOBAL_VOXEL=$VOXEL_GLOBAL" in launcher

    root = REPO / "app.py"
    spec = importlib.util.spec_from_file_location("mecanum_root_app_adr080", root)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    argv = ["--check", "--slam-voxel", "--voxel-global"]
    assert mod._parse_voxel_global_arg(argv) is True
    assert argv == ["--check", "--slam-voxel"]
