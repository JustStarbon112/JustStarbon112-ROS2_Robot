"""The 3D robot window is optional.

app.py must open only two windows: the dashboard and the 2D map view.  The
3D robot view is opened and closed from a button in the dashboard, so the
operator decides when the extra RViz window (and its GPU cost) is needed.
"""

import re
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
LAUNCH_DIR = PACKAGE_DIR / "launch"


def _launch_text(name: str) -> str:
    return (LAUNCH_DIR / name).read_text(encoding="utf-8")


@pytest.mark.parametrize("name", ["desktop.launch.py", "laptop.launch.py"])
def test_bringup_does_not_start_the_3d_window_by_default(name):
    text = _launch_text(name)
    # The 3D window is included conditionally ...
    assert "rviz_3d.launch.py" in text
    assert 'DeclareLaunchArgument("rviz_3d", default_value="false"' in text
    # ... and the 3D RViz node itself is not declared inline any more.
    assert 'name="rviz_robot_3d"' not in text


def test_standalone_3d_launch_exists():
    text = _launch_text("rviz_3d.launch.py")
    assert 'name="rviz_robot_3d"' in text
    # Closing the window must stick, so no respawn here.
    assert "respawn=False" in text


def test_app2_still_opens_both_windows():
    app2 = (PACKAGE_DIR.parents[1] / "app2.py")
    if not app2.exists():                     # installed layout
        app2 = Path(__file__).resolve().parents[3] / "app2.py"
    if not app2.exists():
        pytest.skip("app2.py not available next to the package")
    text = app2.read_text(encoding="utf-8")
    assert "rviz_3d:=true" in text


def test_dashboard_has_a_toggle_for_the_3d_window():
    text = (PACKAGE_DIR / "mecanum_robot" / "dashboard.py").read_text(encoding="utf-8")
    assert "def toggle_rviz_3d" in text
    assert "rviz_3d_button" in text
    # The button opens the standalone 3D launch and closes the window again.
    assert 'rviz_3d.launch.py' in text
    assert re.search(r'_rviz_3d_pids', text)


def test_3d_window_uses_odom_so_robot_shows_without_slam():
    """Fix 2026-11-15: with Fixed Frame `map` and no SLAM/AMCL running, every RobotModel
    link failed its transform ("No transform … to map") and the robot never appeared."""
    text = (PACKAGE_DIR / "rviz" / "mecanum_robot_3d.rviz").read_text(encoding="utf-8")
    assert "Fixed Frame: odom" in text
    assert "Target Frame: map" not in text


def test_3d_window_shows_camera_cloud_and_octomap_projection():
    import yaml
    data = yaml.safe_load((PACKAGE_DIR / "rviz" / "mecanum_robot_3d.rviz").read_text(encoding="utf-8"))
    topics = {d.get("Topic", {}).get("Value") for d in data["Visualization Manager"]["Displays"] if isinstance(d.get("Topic"), dict)}
    assert {"/camera/points_3d", "/map_3d_obstacles"} <= topics


def test_dashboard_runs_octomap_with_slam_and_saves_3d_map():
    text = (PACKAGE_DIR / "mecanum_robot" / "dashboard.py").read_text(encoding="utf-8")
    assert '"octomap.launch.py"' in text and "self._start_octomap_with_slam()" in text
    assert 'self._stop_launch("octomap")' in text
    assert "self._save_map_3d(target)" in text and "octomap_saver_node" in text
    assert "map_subscribe_transient_local:=false" in text  # /map_3d_obstacles là VOLATILE


def test_3d_window_mirrors_slam_amcl_nav2_view():
    """RViz 3D phản chiếu cửa sổ 2D: map trơn, costmap, AMCL, plan, scan + 3D (camera, OctoMap) và công cụ đặt goal."""
    import yaml
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "rviz" / "mecanum_robot_3d.rviz").read_text())
    vm = cfg["Visualization Manager"]
    topics = {d.get("Topic", {}).get("Value") for d in vm["Displays"] if d.get("Enabled") and isinstance(d.get("Topic"), dict)}
    for topic in ("/map/visual_mesh", "/global_costmap/visual_mesh_3d", "/local_costmap/visual_mesh", "/particle_cloud",
                  "/plan_visual", "/transformed_global_plan_visual", "/odom",
                  "/scan/visual", "/camera/points_3d", "/octomap_point_cloud_centers"):
        assert topic in topics, topic
    assert "/local_plan" not in topics and "/plan" not in topics
    all_topics = {d.get("Topic", {}).get("Value") for d in vm["Displays"] if isinstance(d.get("Topic"), dict)}
    assert "/trajectories" in all_topics
    tools = {t["Class"] for t in vm["Tools"]}
    assert {"rviz_default_plugins/SetInitialPose", "nav2_rviz_plugins/GoalTool"} <= tools
    assert vm["Global Options"]["Fixed Frame"] == "odom"


@pytest.mark.parametrize("name", ["mecanum_nav2.rviz", "mecanum_mapping.rviz"])
def test_2d_wsl_config_uses_one_lightweight_costmap_layer(name):
    """WSLg/llvmpipe: Waypoint panel retained, but no duplicate Map/cloud layers."""
    import yaml
    cfg = yaml.safe_load((PACKAGE_DIR / "rviz" / name).read_text(encoding="utf-8"))
    panels = [p.get("Class") for p in cfg.get("Panels", []) if isinstance(p, dict)]
    assert "nav2_rviz_plugins/Navigation 2" in panels
    vm = cfg["Visualization Manager"]
    enabled = {
        (d.get("Topic") or {}).get("Value")
        for d in vm["Displays"]
        if d.get("Enabled") and isinstance(d.get("Topic"), dict)
    }
    assert "/global_costmap/visual_mesh" in enabled
    assert "/local_costmap/visual_mesh" in enabled
    assert "/global_costmap/costmap_visual" not in enabled
    assert "/local_costmap/costmap_visual" not in enabled
    assert "/global_costmap/visual_cloud" not in enabled
    assert "/local_costmap/visual_cloud" not in enabled
    assert "/map/visual_markers" not in enabled
    assert "/plan_visual" not in enabled
    assert "/particle_cloud" not in enabled
    assert "/robot/odom_path" not in enabled
    assert "/robot/path" not in enabled


def test_rviz_mode_manager_sanitizes_old_or_user_configs(monkeypatch):
    """Runtime guard must also clean temp/old configs, not just checked-in files."""
    from mecanum_robot.rviz_mode_manager import RvizModeManager
    monkeypatch.setenv("MECANUM_SOFTWARE_GL", "1")
    cfg = {
        "Panels": [
            {"Class": "rviz_common/Displays"},
            {"Class": "nav2_rviz_plugins/Navigation 2"},
        ],
        "Visualization Manager": {
            "Global Options": {"Frame Rate": 10},
            "Displays": [
                {"Topic": {"Value": "/global_costmap/costmap_visual"}, "Enabled": True},
                {"Topic": {"Value": "/global_costmap/visual_cloud"}, "Enabled": True},
                {"Topic": {"Value": "/map/visual_mesh"}, "Enabled": True},
                {"Topic": {"Value": "/global_costmap/visual_mesh"}, "Enabled": True},
                {"Topic": {"Value": "/local_costmap/visual_mesh"}, "Enabled": True},
                {"Topic": {"Value": "/plan_visual"}, "Enabled": True},
            ],
        },
    }
    vm = cfg["Visualization Manager"]
    RvizModeManager._sanitize_displays(cfg, vm, vm["Global Options"])
    assert [p["Class"] for p in cfg["Panels"]] == ["rviz_common/Displays", "nav2_rviz_plugins/Navigation 2"]
    monkeypatch.setenv("MECANUM_RVIZ_NO_NAV2_PANEL", "1")
    RvizModeManager._sanitize_displays(cfg, vm, vm["Global Options"])
    assert [p["Class"] for p in cfg["Panels"]] == ["rviz_common/Displays"]
    by_topic = {d["Topic"]["Value"]: d for d in vm["Displays"]}
    assert by_topic["/global_costmap/costmap_visual"]["Enabled"] is False
    assert by_topic["/global_costmap/visual_cloud"]["Enabled"] is False
    assert by_topic["/map/visual_mesh"]["Enabled"] is True
    assert by_topic["/global_costmap/visual_mesh"]["Enabled"] is True
    assert by_topic["/local_costmap/visual_mesh"]["Enabled"] is True
    assert by_topic["/plan_visual"]["Enabled"] is False
    assert vm["Global Options"]["Frame Rate"] == 5


@pytest.mark.parametrize("name", ["mecanum_nav2.rviz", "mecanum_mapping.rviz", "mecanum_robot_3d.rviz"])
def test_tf_display_hides_camera_optical_frame(name):
    """RViz 2D hiện trục quang học (z ra trước, y xuống) chồng lên camera_link ⇒ trông 'sai' so với RViz 3D (2026-11-17)."""
    import yaml
    vm = yaml.safe_load((Path(__file__).resolve().parents[1] / "rviz" / name).read_text())["Visualization Manager"]
    tf = [d for d in vm["Displays"] if d["Class"] == "rviz_default_plugins/TF"]
    assert tf
    frames = tf[0]["Frames"]
    assert frames["camera_optical_frame"]["Value"] is False and frames["camera_link"]["Value"] is True


def test_rviz_layer_profiles_isolate_static_and_dynamic(monkeypatch):
    """Profiles A–F: red new-obstacle/camera layers must be opt-in, not default."""
    from mecanum_robot.rviz_mode_manager import RvizModeManager

    topics = (
        "/map/visual_mesh",
        "/global_costmap/visual_mesh",
        "/local_costmap/visual_mesh",
        "/scan/visual",
        "/perception/new_obstacles_markers",
        "/map_3d/visual_mesh",
    )

    def run(profile):
        monkeypatch.setenv("MECANUM_RVIZ_LAYER_PROFILE", profile)
        cfg = {"Visualization Manager": {
            "Global Options": {},
            "Displays": [{"Topic": {"Value": t}, "Enabled": True, "Value": True} for t in topics],
        }}
        vm = cfg["Visualization Manager"]
        RvizModeManager._sanitize_displays(cfg, vm, vm["Global Options"])
        return {d["Topic"]["Value"] for d in vm["Displays"] if d["Enabled"]}

    monkeypatch.setenv("MECANUM_SOFTWARE_GL", "0")
    nav2 = run("nav2")
    assert {"/map/visual_mesh", "/global_costmap/visual_mesh",
            "/local_costmap/visual_mesh", "/scan/visual"} <= nav2
    assert "/perception/new_obstacles_markers" not in nav2
    assert "/map_3d/visual_mesh" not in nav2

    static = run("static")
    assert static == {"/map/visual_mesh", "/global_costmap/visual_mesh"}

    combined = run("combined")
    assert set(topics) <= combined

    # A typo must not accidentally expose dynamic layers.
    fallback = run("does-not-exist")
    assert "/map_3d/visual_mesh" not in fallback
