"""ADR-080 — global Voxel Layer opt-in: static → voxel → inflation, cloud đã xác nhận."""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "mecanum_robot"))

from mecanum_robot.nav2_camera_3d import (  # noqa: E402
    GLOBAL_VOXEL_LAYER, add_camera_3d_layers, add_global_voxel_layer,
)


def _params() -> dict:
    return {
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "plugins": ["static_layer", "obstacle_layer", "inflation_layer"],
            "static_layer": {"plugin": "nav2_costmap_2d::StaticLayer"},
            "inflation_layer": {"plugin": "nav2_costmap_2d::InflationLayer"},
        }}},
        "local_costmap": {"local_costmap": {"ros__parameters": {
            "plugins": ["obstacle_layer", "inflation_layer"],
            "inflation_layer": {"plugin": "nav2_costmap_2d::InflationLayer"},
        }}},
    }


def test_adr080_flag_off_leaves_global_costmap_unchanged():
    original = _params()
    out = add_camera_3d_layers(original)  # camera_3d bật nhưng ADR-080 chưa bật
    assert out["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"] == [
        "static_layer", "obstacle_layer", "inflation_layer"
    ]
    assert "voxel_layer" not in out["global_costmap"]["global_costmap"]["ros__parameters"]
    # local VoxelLayer ADR-017 vẫn như cũ.
    assert "voxel_layer" in out["local_costmap"]["local_costmap"]["ros__parameters"]
    assert original["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"] == [
        "static_layer", "obstacle_layer", "inflation_layer"
    ]


def test_adr080_global_plugins_order_static_voxel_inflation():
    out = add_global_voxel_layer(_params())
    glob = out["global_costmap"]["global_costmap"]["ros__parameters"]
    plugins = glob["plugins"]
    assert plugins == ["static_layer", "voxel_layer", "obstacle_layer", "inflation_layer"]
    assert plugins.index("static_layer") < plugins.index("voxel_layer") < plugins.index("inflation_layer")
    assert plugins[-1] == "inflation_layer"
    layer = glob["voxel_layer"]
    assert layer["plugin"] == "nav2_costmap_2d::VoxelLayer"
    assert layer["combination_method"] == 1       # max, không xoá tường static
    assert layer["publish_voxel_map"] is False
    assert layer["mark_threshold"] == 2
    assert (layer["z_resolution"], layer["z_voxels"], layer["origin_z"]) == (0.05, 12, 0.0)
    assert layer["observation_sources"] == "slam_voxel"
    assert layer["slam_voxel"]["topic"] == "/slam/voxel_projected_cloud"
    assert layer["slam_voxel"]["data_type"] == "PointCloud2"
    assert layer["slam_voxel"]["marking"] is True


def test_adr080_global_layer_does_not_use_raw_depth_cloud():
    assert "camera" not in GLOBAL_VOXEL_LAYER
    assert "yolo" not in GLOBAL_VOXEL_LAYER
    assert "/camera/points_3d" not in str(GLOBAL_VOXEL_LAYER)


def test_adr080_custom_topic_and_no_mutation():
    original = _params()
    out = add_global_voxel_layer(original, topic="/custom/voxel_cloud")
    assert out["global_costmap"]["global_costmap"]["ros__parameters"]["voxel_layer"]["slam_voxel"]["topic"] == "/custom/voxel_cloud"
    assert "voxel_layer" not in original["global_costmap"]["global_costmap"]["ros__parameters"]
