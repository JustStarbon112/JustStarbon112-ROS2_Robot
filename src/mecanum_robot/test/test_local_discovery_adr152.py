"""ADR-152: Nav2/AMCL/SLAM discover qua Discovery Server cục bộ, tách khỏi server chung với Pi."""
from pathlib import Path
from types import SimpleNamespace

from mecanum_robot import local_discovery as ld

ROOT = Path(__file__).resolve().parents[3]
PKG = Path(__file__).resolve().parents[1] / "mecanum_robot"


def test_discovery_values():
    assert ld.laptop_discovery_value("10.200.0.1:11812", 11813) == "10.200.0.1:11812;127.0.0.1:11813"
    # giá trị đã kép không bị nhân đôi
    assert ld.laptop_discovery_value("10.200.0.1:11812;127.0.0.1:11813", 11813) == "10.200.0.1:11812;127.0.0.1:11813"
    assert ld.local_only_discovery_value(11813) == ";127.0.0.1:11813"


def test_role_env_only_for_nav_roles_when_active():
    base = {"ROS_DISCOVERY_SERVER": "10.200.0.1:11812;127.0.0.1:11813", ld.ACTIVE_ENV: "1", "X": "y"}
    for role in ("navigation", "localization", "slam"):
        env = ld.role_env(role, base, 11813)
        assert env["ROS_DISCOVERY_SERVER"] == ";127.0.0.1:11813"
        assert env["ROS_SUPER_CLIENT"] == "TRUE" and env["X"] == "y"
    for role in ("rviz", "usb_joy", "rviz3d"):
        assert ld.role_env(role, base, 11813) is None
    # server cục bộ không chạy ⇒ giữ hành vi cũ
    assert ld.role_env("navigation", {"ROS_DISCOVERY_SERVER": "10.200.0.1:11812"}, 11813) is None


def test_start_returns_none_when_disabled_or_port_busy(monkeypatch):
    monkeypatch.setenv("MECANUM_LOCAL_DISCOVERY", "0")
    assert ld.start_local_discovery_server(popen=lambda *a, **k: 1 / 0) is None
    monkeypatch.setenv("MECANUM_LOCAL_DISCOVERY", "1")
    monkeypatch.setattr(ld, "stop_local_discovery_server", lambda: None)
    monkeypatch.setattr(ld, "server_binary", lambda: "/bin/true")
    called = []
    assert ld.start_local_discovery_server(
        popen=lambda *a, **k: called.append(a), listening=lambda port: True) is None
    assert called == []  # cổng bận: không chạy server thứ hai


def test_start_success_registers_and_returns_endpoint(monkeypatch, tmp_path):
    monkeypatch.setenv("MECANUM_LOCAL_DISCOVERY", "1")
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setattr(ld, "stop_local_discovery_server", lambda: None)
    monkeypatch.setattr(ld, "server_binary", lambda: "/opt/ros/humble/bin/fast-discovery-server")
    registered = []
    monkeypatch.setattr(ld.process_groups, "register", lambda pid, name: registered.append((pid, name)))
    seen = {}
    state = {"n": 0}

    def popen(cmd, **kw):
        seen["cmd"] = cmd
        seen["new_session"] = kw.get("start_new_session")
        return SimpleNamespace(pid=4242, poll=lambda: None)

    def listening(port):
        state["n"] += 1
        return state["n"] > 2  # lần kiểm tra trước khi chạy: rảnh; sau đó mở dần

    assert ld.start_local_discovery_server(11813, wait_s=2.0, popen=popen, listening=listening) == "127.0.0.1:11813"
    assert seen["cmd"][1:] == ["-i", "1", "-l", "127.0.0.1", "-p", "11813"]
    assert seen["new_session"] is True
    assert registered == [(4242, "local_discovery")]


def test_dashboard_and_app_wiring():
    dash = (PKG / "dashboard.py").read_text(encoding="utf-8")
    assert "env=role_env(role)" in dash
    app = (PKG / "app.py").read_text(encoding="utf-8")
    start = app.index("start_local_discovery_server()")
    assert start < app.index("bringup = subprocess.Popen(") and start < app.index("rclpy.init(args=args)")
    assert start > app.index("leftover = process_groups.stop_registered()")  # không bị chính bước dọn mồ côi giết
    stop_sh = (ROOT / "run_robot.sh").read_text(encoding="utf-8")
    assert "fast-discovery-server -i 1 -l 127" in stop_sh
    assert '"--no-daemon"' in (PKG / "nav2_virtual.py").read_text(encoding="utf-8")
