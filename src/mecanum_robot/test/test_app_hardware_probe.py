"""Launcher `app.py` phải cho dashboard thấy phần cứng Pi qua Discovery Server.

Reproduce 2026-11-21 23:25: dashboard được khởi động từ launcher top-level
thiếu ``ROS_SUPER_CLIENT=TRUE``. Với env đó, ``ros2 topic list`` trống và
``ros2 topic echo /robot/hardware/status`` báo "does not appear to be
published yet", dù cùng lệnh với ``ROS_SUPER_CLIENT=TRUE`` thấy 8/8 topic.
Kết quả là ESP32/STM32/IMU/LiDAR đều hiện OFFLINE trong dashboard.
"""

import importlib.util
import json
from pathlib import Path
from unittest import mock

import pytest


WORKSPACE = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location("top_level_mecanum_app", WORKSPACE / "app.py")
app = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(app)


def test_workspace_points_to_repo_root():
    from mecanum_robot.dds_health import WORKSPACE as DDS_WORKSPACE
    assert app.WORKSPACE == WORKSPACE
    assert DDS_WORKSPACE == WORKSPACE
    assert (app.WORKSPACE / "install" / "setup.bash").exists()


FRESH_STATUS = json.dumps({
    "src": "pi_hardware_bridge",
    "esp32_connected": True,
    "esp32_age_s": 0.05,
    "stm32_connected": True,
    "stm32_age_s": 0.30,
}) + "\n---\n"


def test_parse_status_probe_ignores_ros_separator():
    assert app.parse_status_probe("rác\n" + FRESH_STATUS)["esp32_connected"] is True
    assert app.parse_status_probe("không có JSON") is None
    assert app.parse_status_probe("{không hợp lệ}\n---") is None


def test_probe_env_is_super_client():
    env = app.dds_probe_env("10.200.0.1:11812")
    assert env["ROS_SUPER_CLIENT"] == "TRUE"
    assert env["ROS_DOMAIN_ID"] == "17"
    assert env["ROS_DISCOVERY_SERVER"] == "10.200.0.1:11812"
    assert env["ROS_LOCALHOST_ONLY"] == "0"
    profile = Path(env["FASTRTPS_DEFAULT_PROFILES_FILE"])
    assert profile.is_file()
    assert profile.name == "laptop.xml"


@pytest.mark.parametrize(
    "raw,expected",
    [
        (FRESH_STATUS, True),
        (json.dumps({
            "src": "pi_hardware_bridge",
            "esp32_connected": True,
            "esp32_age_s": 9.0,
            "stm32_connected": True,
            "stm32_age_s": 0.1,
        }), False),
        (json.dumps({
            "src": "pi_hardware_bridge",
            "esp32_connected": False,
            "esp32_age_s": 0.1,
            "stm32_connected": True,
            "stm32_age_s": 0.1,
        }), False),
        ("", False),
    ],
)
def test_status_visibility_requires_fresh_pi_bridge(raw, expected):
    with mock.patch.object(app, "dds_topic_sample", return_value=raw or None):
        assert app.pi_hardware_status_visible("10.200.0.1:11812", WORKSPACE) is expected


def test_hardware_report_checks_all_three_paths():
    def fake_sample(_endpoint, topic, *_args, **_kwargs):
        return {
            "/robot/hardware/status": FRESH_STATUS,
            "/scan_full": "header:\n  stamp: ...",
            "/imu/data_raw": "header:\n  stamp: ...",
        }[topic]

    with mock.patch.object(app, "dds_topic_sample", side_effect=fake_sample):
        report = app.hardware_dds_report("10.200.0.1:11812", WORKSPACE, imu_timeout_s=5.0)
    assert all(report.values())
    assert set(report) == {
        "ESP32/STM32 (/robot/hardware/status)",
        "LiDAR (/scan_full)",
        "IMU (/imu/data_raw)",
    }


def test_dashboard_launch_exports_super_client():
    # `command` là chuỗi bash nội bộ của main(); test nguồn để khoá regression
    # trong khi vẫn giữ main() không cần GUI/ROS khi import.
    source = (WORKSPACE / "app.py").read_text(encoding="utf-8")
    assert "ROS_SUPER_CLIENT=TRUE" in source
    assert "exec ros2 run mecanum_robot dashboard" in source


@pytest.mark.parametrize(
    "relative_path,node_name",
    [
        ("src/mecanum_robot/mecanum_robot/ros_bridge.py", "mecanum_dashboard"),
        ("src/mecanum_robot/mecanum_robot/imu_timestamp_sync.py", "imu_timestamp_sync"),
        ("src/mecanum_robot/mecanum_robot/laptop_controller.py", "robot_controller"),
    ],
)
def test_laptop_nodes_match_pi_endpoints(relative_path, node_name):
    """rclpy + Discovery Server: parameter services chặn endpoint Pi (đo 2026-11-21).

    Đo trực tiếp: cùng node tạo mặc định nhận 0 mẫu/6 s, đặt
    ``start_parameter_services=False`` nhận 31 mẫu (1 sub) / 88 mẫu (3 sub,
    có pre-spin). Cả dashboard, IMU sync và controller đều tiêu thụ topic Pi.
    """
    source = (WORKSPACE / relative_path).read_text(encoding="utf-8")
    assert (
        'super().__init__("%s", start_parameter_services=False)' % node_name
    ) in source
    assert "rclpy.spin_once(self, timeout_sec=0.05)" in source
