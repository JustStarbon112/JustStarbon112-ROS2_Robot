"""ADR-030: mode NL của controller (trợ lý AI) dùng đúng cổng an toàn MANUAL; dashboard nút AI + DỪNG KHẨN tắt AI."""
from pathlib import Path

from mecanum_robot.control_logic import (CONTROL_MODES, MANUAL_ENVELOPE_MODES, TWIST_STREAM_MODES, mcu_mode_for,
                                         normalize_control_mode)

PKG = Path(__file__).resolve().parents[1]


def test_nl_is_a_valid_mode_and_unknown_falls_back_to_stop():
    assert "NL" in CONTROL_MODES
    assert normalize_control_mode("nl") == "NL"
    assert normalize_control_mode("FLY") == "STOP" and normalize_control_mode("") == "STOP"


def test_nl_uses_manual_safety_envelope():
    assert "NL" in TWIST_STREAM_MODES          # 0.6 s mất lệnh ⇒ dừng
    assert "NL" in MANUAL_ENVELOPE_MODES       # trần PWM tay
    assert mcu_mode_for("NL") == "MANUAL" and mcu_mode_for("NAV") == "MANUAL" and mcu_mode_for("AUTO") == "AUTO"


def test_controller_accepts_cmd_vel_nl_only_in_nl_mode():
    src = (PKG / "mecanum_robot" / "laptop_controller.py").read_text()
    body = src[src.index("def on_nl_cmd_vel"):src.index("def on_mit_cmd_vel")]
    assert 'if self.mode != "NL":' in body and "return" in body
    assert "self._apply_twist_command(msg, is_nav=False)" in body          # cùng đường với MANUAL
    assert '"/cmd_vel_nl", self.on_nl_cmd_vel' in src
    assert "self.mode = normalize_control_mode(requested)" in src


def test_dashboard_ai_button_and_red_stop_disables_ai():
    src = (PKG / "mecanum_robot" / "dashboard.py").read_text()
    assert '("AI", "NL", "mode")' in src
    req = src[src.index("def request_control_mode"):src.index("def on_nav_speed_changed")]
    assert 'elif mode == "NL":' in req and "self.set_ai_enabled(False)" in req
    assert "def on_ai_action" in src and 'kind == "estop"' in src
