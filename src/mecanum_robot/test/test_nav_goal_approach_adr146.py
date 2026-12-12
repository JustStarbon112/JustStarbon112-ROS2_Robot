"""ADR-146: robot phải tới được đích — lệnh tiếp cận nhỏ của MPPI không bị xoá; dung sai planner ≤ goal checker."""
import re
from pathlib import Path

import yaml

from mecanum_robot.control_logic import nav_command_is_noise, nav_low_speed_boost_factor
from mecanum_robot.kinematics import body_to_wheel_rpm

ROOT = Path(__file__).resolve().parents[1]
NAV2 = (ROOT / "config" / "nav2_params.yaml").read_text(encoding="utf-8")


def _peak(vx, vy, wz):
    rpm = body_to_wheel_rpm(vx, vy, wz, 0.2, 0.2, 0.04, 60.0)
    return max(abs(v) for v in rpm)


def test_final_approach_command_from_log_is_boosted_not_zeroed():
    vx, wz = 0.016, -0.043                   # log 2026-12-06: pre-CollisionMonitor 0.016/0.000/-0.043
    assert not nav_command_is_noise(vx, wz)
    factor = nav_low_speed_boost_factor(_peak(vx, 0.0, wz), 16.0, vx, wz, 0.25, 1.1)
    assert factor > 1.0
    assert vx * factor <= 0.25 and abs(wz * factor) <= 1.1


def test_small_yaw_alignment_is_not_zeroed():
    assert not nav_command_is_noise(0.0, 0.05)


def test_real_noise_still_zeroed():
    assert nav_command_is_noise(0.004, 0.01)
    assert nav_command_is_noise(0.0, 0.0)


def test_planner_endpoint_within_goal_checker():
    planner = float(re.search(r"GridBased\.tolerance:\s*([0-9.]+)", NAV2).group(1))
    goal = float(re.search(r"xy_goal_tolerance:\s*([0-9.]+)", NAV2).group(1))
    assert planner < goal <= 0.15


def test_adr146_does_not_repeat_adr142_lifecycle_risk():
    # ADR-142 đổi progress checker + batch rồi Nav2 kẹt lifecycle; ADR-146 không đụng hai thứ đó.
    assert "plugin: nav2_controller::SimpleProgressChecker" in NAV2
    assert "PoseProgressChecker" not in NAV2
    assert re.search(r"batch_size:\s*400\b", NAV2)


def test_odom_arrow_hidden_in_2d_rviz():
    for name in ("mecanum_nav2.rviz", "mecanum_mapping.rviz"):
        cfg = yaml.safe_load((ROOT / "rviz" / name).read_text(encoding="utf-8"))
        odo = [d for d in cfg["Visualization Manager"]["Displays"]
               if d.get("Class") == "rviz_default_plugins/Odometry"]
        assert odo and all(d["Enabled"] is False for d in odo)


def test_mode_manager_hides_odom_arrow_in_old_configs():
    from mecanum_robot.rviz_mode_manager import RvizModeManager
    cfg = {"Visualization Manager": {"Global Options": {}, "Displays": [
        {"Class": "rviz_default_plugins/Odometry", "Topic": {"Value": "/odom"}, "Enabled": True},
        {"Class": "rviz_default_plugins/Path", "Topic": {"Value": "/transformed_global_plan_visual"}, "Enabled": True},
    ]}}
    vm = cfg["Visualization Manager"]
    RvizModeManager._sanitize_displays(cfg, vm, vm["Global Options"])
    assert vm["Displays"][0]["Enabled"] is False
    assert vm["Displays"][1]["Enabled"] is True
