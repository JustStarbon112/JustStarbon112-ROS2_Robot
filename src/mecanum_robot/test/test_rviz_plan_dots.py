"""ADR-094: global plan là đường LIỀN xanh lá trên topic /plan thật."""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
CONFIGS = (
    ROOT / "src" / "mecanum_robot" / "rviz" / "mecanum_nav2.rviz",
    ROOT / "src" / "mecanum_robot" / "rviz" / "mecanum_mapping.rviz",
    ROOT / "src" / "mecanum_robot" / "rviz" / "mecanum_robot_3d.rviz",
)


def _plan_display(path: Path) -> dict:
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    displays = doc["Visualization Manager"]["Displays"]
    for display in displays:
        name = str(display.get("Name", ""))
        if "/plan" in name or name == "Global plan":
            return display
    raise AssertionError(f"Không tìm thấy display /plan trong {path.name}")


def test_global_plan_is_green_lines():
    for path in CONFIGS:
        display = _plan_display(path)
        assert display["Topic"]["Value"] == "/plan_visual"
        assert "z-lifted" in display["Name"]
        assert display["Line Style"] == "Lines"
        assert str(display["Color"]) == "0; 220; 80"
        assert float(display["Line Width"]) >= 0.05
        # Không đổi topic sang Path giả để lấy màu: vẫn là planner thật.
        assert display["Class"] == "rviz_default_plugins/Path"


def test_local_path_uses_mppi_transformed_plan_not_fake_local_plan():
    for path in CONFIGS:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
        displays = doc["Visualization Manager"]["Displays"]
        local = [d for d in displays if d.get("Topic", {}).get("Value") == "/transformed_global_plan_visual"]
        assert local, f"missing MPPI transformed plan in {path.name}"
        assert local[0]["Class"] == "rviz_default_plugins/Path"
        assert all(d.get("Topic", {}).get("Value") != "/local_plan" for d in displays)


def test_odometry_uses_real_odom_and_trail_is_named_separately():
    for path in CONFIGS:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
        displays = doc["Visualization Manager"]["Displays"]
        odom = [d for d in displays if d.get("Topic", {}).get("Value") == "/odom"]
        assert odom and odom[0]["Class"] == "rviz_default_plugins/Odometry"
        if path.name != "mecanum_robot_3d.rviz":
            trail = [d for d in displays if d.get("Topic", {}).get("Value") == "/robot/odom_path"]
            assert trail
            assert "odom_path" in trail[0]["Name"]


def test_path_visual_lift_preserves_xy_and_only_raises_z():
    import pytest
    pytest.importorskip("nav_msgs")
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    from mecanum_robot.costmap_visualizer import lift_path_z
    src = Path()
    src.header.frame_id = "map"
    pose = PoseStamped()
    pose.pose.position.x = 1.25
    pose.pose.position.y = -0.5
    pose.pose.position.z = 0.0
    src.poses = [pose]
    out = lift_path_z(src, 0.06)
    assert out.header.frame_id == "map"
    assert out.poses[0].pose.position.x == 1.25
    assert out.poses[0].pose.position.y == -0.5
    assert out.poses[0].pose.position.z == 0.06
    assert src.poses[0].pose.position.z == 0.0


def test_mppi_visualization_is_launch_overlay_not_nav2_params_mutation():
    launch = (ROOT / "src" / "mecanum_robot" / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    params = (ROOT / "src" / "mecanum_robot" / "config" / "nav2_params.yaml").read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument(\n        "mppi_visualize"' in launch
    assert 'follow["visualize"] = True' in launch
    assert 'visualizer.setdefault("trajectory_step", 10)' in launch
    assert 'visualizer.setdefault("time_step", 5)' in launch
    # The canonical params file must keep the control default and byte hash.
    assert "      visualize: false\n" in params
