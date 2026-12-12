"""ADR-151: làm mới Discovery Server khi mở app (participant cũ làm Nav2 lifecycle chậm)."""
import importlib.util
import subprocess
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location("top_level_mecanum_app_adr151", WORKSPACE / "app.py")
app = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(app)

SHOW = "ActiveState=active\nActiveEnterTimestampMonotonic=4327748\n"


def test_age_parsed_from_systemctl_show():
    assert abs(app.discovery_server_age_s(SHOW, 17369.38) - (17369.38 - 4.327748)) < 1e-6
    assert app.discovery_server_age_s("ActiveState=inactive\nActiveEnterTimestampMonotonic=5\n", 100.0) is None
    assert app.discovery_server_age_s("ActiveState=active\nActiveEnterTimestampMonotonic=0\n", 100.0) is None


def test_refresh_only_when_old_and_not_disabled():
    assert app.should_refresh_discovery(17000.0, {})
    assert not app.should_refresh_discovery(120.0, {})
    assert not app.should_refresh_discovery(None, {})
    assert not app.should_refresh_discovery(17000.0, {"MECANUM_REFRESH_DISCOVERY": "0"})


class _Runner:
    def __init__(self, show, restart_rc):
        self.show, self.restart_rc, self.calls = show, restart_rc, []

    def __call__(self, cmd, **_kw):
        self.calls.append(cmd)
        if cmd[0] == "systemctl":
            return subprocess.CompletedProcess(cmd, 0, stdout=self.show, stderr="")
        return subprocess.CompletedProcess(cmd, self.restart_rc, stdout="", stderr="sudo: a password is required")


def _old_server_show():
    uptime = float(Path("/proc/uptime").read_text().split()[0])
    entered_us = max(1, int((uptime - 3600.0) * 1e6))
    return f"ActiveState=active\nActiveEnterTimestampMonotonic={entered_us}\n"


def test_restart_uses_non_interactive_sudo(monkeypatch):
    monkeypatch.delenv("MECANUM_REFRESH_DISCOVERY", raising=False)
    runner = _Runner(_old_server_show(), 0)
    assert app.refresh_discovery_server_if_stale(runner) is True
    assert runner.calls[-1] == ["sudo", "-n", "/usr/bin/systemctl", "restart", "fastdds-discovery.service"]


def test_missing_sudo_rights_prints_hint_and_continues(monkeypatch, capsys):
    monkeypatch.delenv("MECANUM_REFRESH_DISCOVERY", raising=False)
    runner = _Runner(_old_server_show(), 1)
    assert app.refresh_discovery_server_if_stale(runner) is False
    assert "install_laptop_units.sh" in capsys.readouterr().err


def test_fresh_server_is_left_alone(monkeypatch):
    monkeypatch.delenv("MECANUM_REFRESH_DISCOVERY", raising=False)
    uptime = float(Path("/proc/uptime").read_text().split()[0])
    show = f"ActiveState=active\nActiveEnterTimestampMonotonic={int((uptime - 30.0) * 1e6)}\n"
    runner = _Runner(show, 0)
    assert app.refresh_discovery_server_if_stale(runner) is False
    assert all(c[0] != "sudo" for c in runner.calls)


def test_wiring_installer_stop_and_bond_timeout():
    src = (WORKSPACE / "app.py").read_text(encoding="utf-8")
    assert src.index("refresh_discovery_server_if_stale():") < src.index("if not wait_for_discovery_server():")
    installer = (WORKSPACE / "tools" / "systemd" / "install_laptop_units.sh").read_text(encoding="utf-8")
    assert "NOPASSWD: /usr/bin/systemctl restart fastdds-discovery.service" in installer
    assert "visudo -cf" in installer and "/etc/sudoers.d/mecanum-discovery" in installer
    stop = (WORKSPACE / "run_robot.sh").read_text(encoding="utf-8")
    assert "launcher.refresh_discovery_server_if_stale()" in stop
    launch = (WORKSPACE / "src" / "mecanum_robot" / "launch" / "navigation_stack.launch.py").read_text(encoding="utf-8")
    assert '{"bond_timeout": 30.0}' in launch
