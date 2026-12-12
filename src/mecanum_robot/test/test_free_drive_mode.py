"""--free: lightweight manual drive with camera/YOLO but no Nav2/AMCL."""

from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
PKG = REPO / "src" / "mecanum_robot"


def test_launcher_free_forces_yolo_and_disables_nav_stack():
    src = (REPO / "run_robot.sh").read_text(encoding="utf-8")
    assert "--free)" in src
    assert "FREE=1" in src
    assert "MECANUM_FREE_DRIVE=$FREE" in src
    assert "AI=0; YOLO=1; CAM3D=1" in src
    assert "SLAM_VOXEL=0; VOXEL_GLOBAL=0" in src


def test_launcher_free_ai_enables_voice_but_keeps_nav_stack_off():
    src = (REPO / "run_robot.sh").read_text(encoding="utf-8")
    assert "--free-ai)" in src
    assert "FREE_AI=1; AI=1; YOLO=1; CAM3D=1" in src
    assert "MECANUM_FREE_AI=$FREE_AI" in src
    assert 'export MECANUM_AI_ALWAYS_LISTEN="${MECANUM_AI_ALWAYS_LISTEN:-0}"' in src
    assert "MECANUM_AI_TTS" in src
    assert 'export MECANUM_WAKE_WORD="${MECANUM_WAKE_WORD:-robot}"' in src
    assert 'export MECANUM_VOICE_DOMAIN_FILTER="${MECANUM_VOICE_DOMAIN_FILTER:-1}"' in src
    assert "bấm nút AI" in src
    assert "SLAM_VOXEL=0; VOXEL_GLOBAL=0" in src


def test_app_selects_free_drive_launch():
    src = (PKG / "mecanum_robot" / "app.py").read_text(encoding="utf-8")
    assert 'MECANUM_FREE_DRIVE' in src
    assert 'launch_file = "free_drive.launch.py"' in src


def test_free_launch_has_no_nav_amcl_slam_or_rviz():
    src = (PKG / "launch" / "free_drive.launch.py").read_text(encoding="utf-8")
    for forbidden in ("rviz2", "amcl", "navigation_stack", "slam_toolbox"):
        assert forbidden not in src
    assert 'executable="costmap_visualizer"' not in src
    assert 'launch_arguments={"visualizer": "false"}' in src
    assert 'executable="gamepad"' in src
    assert 'executable="robot_state_publisher"' in src


def test_state_estimation_costmap_node_is_optional():
    src = (PKG / "launch" / "state_estimation.launch.py").read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument("visualizer"' in src
    assert 'condition=IfCondition(LaunchConfiguration("visualizer"))' in src


def test_dashboard_blocks_nav_stack_in_free_mode():
    src = (PKG / "mecanum_robot" / "dashboard.py").read_text(encoding="utf-8")
    assert 'self.free_drive_mode =' in src
    assert "Chế độ --free không chạy SLAM/AMCL/Nav2" in src
    assert "Chế độ --free chỉ lái tay, không chạy AMCL" in src
    assert "Chế độ --free không chạy Nav2" in src
    assert "Free-drive chưa bật AI" in src
    assert "./run_robot.sh --free-ai" in src


def test_ai_assistant_blocks_nav2_goto_in_free_drive():
    src = (REPO / "src" / "mecanum_ai" / "mecanum_ai" / "ai_assistant_node.py").read_text(
        encoding="utf-8"
    )
    assert 'self.free_drive = os.environ.get("MECANUM_FREE_DRIVE", "0") == "1"' in src
    assert "Free-drive không có bản đồ/AMCL/Nav2" in src
