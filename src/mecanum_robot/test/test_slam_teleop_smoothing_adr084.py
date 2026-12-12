"""ADR-084: opt-in làm mượt tay cầm khi SLAM; mặc định TẮT, không nới ngưỡng dừng ADR-050."""
from pathlib import Path

import pytest

from mecanum_robot.control_logic import slam_teleop_smooth_factor

PKG = Path(__file__).resolve().parents[1] / "mecanum_robot"


def _src(name: str) -> str:
    return (PKG / name).read_text(encoding="utf-8")


def test_factor_ramps_down_but_keeps_hard_stop():
    start, hold = 0.15, 0.30
    assert slam_teleop_smooth_factor(0.05, start, hold) == 1.0
    assert slam_teleop_smooth_factor(start, start, hold) == 1.0
    assert slam_teleop_smooth_factor(0.225, start, hold) == pytest.approx(0.5)
    assert 0.0 < slam_teleop_smooth_factor(0.299, start, hold) < 0.01
    assert slam_teleop_smooth_factor(hold, start, hold) == 0.0
    # Encoder gap đo được 0.53 s trong log giật: vẫn dừng hẳn như ADR-050.
    assert slam_teleop_smooth_factor(0.53, start, hold) == 0.0
    for age in (0.0, 0.12, 0.16, 0.25, 0.29, 0.30, 0.75):
        assert 0.0 <= slam_teleop_smooth_factor(age, start, hold) <= 1.0


def test_factor_rejects_bad_window():
    with pytest.raises(ValueError):
        slam_teleop_smooth_factor(0.2, 0.30, 0.30)
    with pytest.raises(ValueError):
        slam_teleop_smooth_factor(0.2, 0.40, 0.30)
    with pytest.raises(ValueError):
        slam_teleop_smooth_factor(0.2, -0.1, 0.30)


def test_controller_wiring_defaults_off_and_does_not_extend_blind_window():
    src = _src("laptop_controller.py")
    assert "ENCODER_STALL_HOLD_S = 0.30" in src
    assert "SLAM_TELEOP_SMOOTH_START_S = 0.15" in src
    assert 'SLAM_TELEOP_SMOOTH_TOPIC = "/robot/slam_teleop_smoothing"' in src
    assert (
        'self.declare_parameter("slam_teleop_smoothing", '
        'os.environ.get("MECANUM_SLAM_TELEOP_SMOOTH", "0") == "1")' in src
    )
    assert "self.slam_teleop_smoothing = bool(self.get_parameter(\"slam_teleop_smoothing\").value)" in src
    assert "Bool, SLAM_TELEOP_SMOOTH_TOPIC, self.on_slam_teleop_smoothing, COMMAND_QOS" in src
    assert "def on_slam_teleop_smoothing(self, msg: Bool) -> None:" in src
    # Ramp phải đứng TRƯỚC guard dừng cứng ADR-050 để tại 0.30 s lệnh đã về 0.
    ramp = src.index("# ADR-084 (opt-in): giảm dần lệnh tay")
    hard_stop = src.index("Encoder ESP32 trễ {now - self.last_esp_time:.2f}s")
    assert ramp < hard_stop
    assert "slam_teleop_smooth_factor(" in src[ramp:hard_stop]
    # Chỉ áp dụng cho tay cầm/NL, có PID và encoder đã từng về.
    body = src[ramp:hard_stop]
    assert 'self.mode in ("MANUAL", "NL")' in body
    assert "self.pid_enabled" in body
    assert "self.last_esp_time > 0.0" in body


def test_bridge_publishes_latched_opt_in():
    src = _src("ros_bridge.py")
    assert "self.slam_teleop_smoothing_pub = self.create_publisher(" in src
    assert 'Bool, "/robot/slam_teleop_smoothing", rviz_mode_qos' in src
    assert "def set_slam_teleop_smoothing(self, enabled: bool) -> None:" in src
    assert "self.slam_teleop_smoothing_pub.publish(Bool(data=bool(enabled)))" in src


def test_dashboard_env_opt_in_is_published():
    src = _src("dashboard.py")
    assert "self.slam_teleop_smooth_check" not in src
    assert 'os.environ.get("MECANUM_SLAM_TELEOP_SMOOTH", "0") == "1"' in src
    assert "self.ros.set_slam_teleop_smoothing(" in src
    assert "def _on_slam_teleop_smoothing_toggled(self, checked: bool) -> None:" in src
