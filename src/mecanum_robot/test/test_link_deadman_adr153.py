"""ADR-153: Pi dừng bánh khi mất lệnh laptop (tunnel đứng); Nav2 giảm tốc khi link xấu."""
from types import SimpleNamespace

import pytest

from mecanum_robot.control_logic import link_speed_factor

hb = pytest.importorskip("mecanum_robot.hardware_bridge")


class _Log:
    def __init__(self):
        self.lines = []

    def warning(self, msg, **_):
        self.lines.append(("W", msg))

    def info(self, msg, **_):
        self.lines.append(("I", msg))


class _Stm:
    def __init__(self):
        self.lines = []

    def write_line(self, value):
        self.lines.append(value)
        return True


def _bridge(now, cmd_age, mode=1):
    node = hb.HardwareBridge.__new__(hb.HardwareBridge)
    log = _Log()
    node.get_logger = lambda: log
    node.stm = _Stm()
    node.laptop_link_timeout_s = 0.45
    node.last_laptop_cmd_time = now - cmd_age
    node.laptop_link_lost = False
    node.last_esp_data = {"mode": mode, "safety_stop": False, "motion_pwm": 120}
    node.last_esp_frame_time = now
    node.last_scan_time = 0.0
    node.lidar_cm = (None, None, None, None)
    node.last_safety_value = None
    node.last_safety_write = 0.0
    return node, log


def test_manual_mode_stops_when_laptop_commands_stale():
    node, log = _bridge(100.0, cmd_age=0.6, mode=1)
    assert node.local_safety_stop(100.0) is True
    assert any("Mất lệnh laptop" in m for _, m in log.lines)


def test_manual_mode_free_when_laptop_commands_fresh():
    node, _ = _bridge(100.0, cmd_age=0.05, mode=1)
    assert node.local_safety_stop(100.0) is False


def test_new_laptop_command_clears_deadman_immediately(monkeypatch):
    node, log = _bridge(100.0, cmd_age=1.0, mode=1)
    assert node.local_safety_stop(100.0) is True
    monkeypatch.setattr(hb.time, "monotonic", lambda: 100.0)
    node.on_stm_tx(SimpleNamespace(data="HB"))
    assert node.stm.lines[0] == "HB"
    assert node.stm.lines[-1] == "SAFETY,0"
    assert node.laptop_link_lost is False
    assert any("gỡ deadman" in m for _, m in log.lines)


def test_stm32_tx_subscription_uses_deadman_callback():
    from pathlib import Path
    src = Path(hb.__file__).read_text(encoding="utf-8")
    assert '"/robot/bridge/stm32/tx", self.on_stm_tx' in src
    cfg = (Path(hb.__file__).resolve().parents[1] / "config" / "robot.yaml").read_text(encoding="utf-8")
    assert "laptop_link_timeout_s: 0.45" in cfg


def test_link_speed_factor_levels_and_recovery():
    now = 1000.0
    assert link_speed_factor([], now) == 1.0
    assert link_speed_factor([now - 1, now - 2], now) == 1.0
    assert link_speed_factor([now - 1, now - 2, now - 3], now) == 0.6
    assert link_speed_factor([now - 0.5 * i for i in range(8)], now) == 0.4
    # hết sự kiện trong cửa sổ 10 s ⇒ trả 100 %
    assert link_speed_factor([now - 11 - i for i in range(10)], now) == 1.0
