"""ADR-049: Nav2 dùng WHEELRPM vòng kín không trần chỉ khi PID bật + encoder tươi."""
import inspect
import types

import pytest

lc = pytest.importorskip("mecanum_robot.laptop_controller")


def _ready(pid, esp_time, now):
    obj = types.SimpleNamespace(pid_enabled=pid, last_esp_time=esp_time)
    return lc.RobotController.nav_closed_loop_ready(obj, now) if hasattr(lc, "RobotController") else \
        next(c for c in vars(lc).values() if inspect.isclass(c) and hasattr(c, "nav_closed_loop_ready")).nav_closed_loop_ready(obj, now)


def test_closed_loop_requires_pid_and_fresh_encoder():
    assert _ready(True, 10.0, 10.1)
    assert not _ready(True, 10.0, 10.5)      # encoder cũ ⇒ quay về trần firmware
    assert not _ready(False, 10.0, 10.1)     # PID tắt ⇒ vòng hở có trần
    assert not _ready(True, 0.0, 10.1)       # chưa từng có encoder


def test_nav_path_sends_uncapped_only_when_closed_loop():
    src = inspect.getsource(next(c for c in vars(lc).values()
                                 if inspect.isclass(c) and hasattr(c, "nav_closed_loop_ready"))._apply_twist_command)
    assert "None if nav_closed_loop else effective_nav_pwm_limit" in src
    assert 'telemetry.get("fw") == "GATEWAY_V3_NAVPWM120_20K_ARMED"' in src


def test_dashboard_has_one_visible_nav_speed_slider():
    from pathlib import Path

    src = (Path(__file__).resolve().parents[1] / "mecanum_robot" / "dashboard.py").read_text(
        encoding="utf-8"
    )
    assert "Tốc độ tối đa Nav2 (PWM)" in src
    assert "self.nav_speed_slider.hide()" in src
    assert "self.ros.set_nav_speed_scale(100)" in src
    assert "→ tốc độ tối đa" in src


def test_nav_pwm_slider_reports_pwm_rpm_and_mps():
    from pathlib import Path

    src = (Path(__file__).resolve().parents[1] / "mecanum_robot" / "dashboard.py").read_text(
        encoding="utf-8"
    )
    assert "rpm = pwm_to_rpm(value)" in src
    assert "mps = rpm_to_mps(rpm, 0.040)" in src
    assert "≈ {mps:.3f} m/s" in src
