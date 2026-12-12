"""Tự chữa netsh portproxy camera sau khi khởi động lại Windows."""
import socket

from mecanum_robot import portproxy_check as pc


def test_needs_restart_only_when_pi_alive_and_gateway_closed():
    assert pc.portproxy_needs_restart(gateway_ok=False, pi_ok=True)
    assert not pc.portproxy_needs_restart(gateway_ok=True, pi_ok=True)
    assert not pc.portproxy_needs_restart(gateway_ok=False, pi_ok=False)


def test_tcp_open_detects_listener():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]
    try:
        assert pc.tcp_open("127.0.0.1", port, timeout=0.5)
    finally:
        server.close()
    assert not pc.tcp_open("127.0.0.1", port, timeout=0.5)


def test_ensure_flow(monkeypatch):
    logs = []
    monkeypatch.setattr(pc, "running_in_wsl", lambda: True)
    monkeypatch.delenv("MECANUM_FIX_PORTPROXY", raising=False)
    state = {"gateway": False, "restarted": 0}

    def fake_open(host, port, timeout=1.5):
        return state["gateway"] if host == "172.26.128.1" else True

    def fake_restart():
        state["restarted"] += 1
        state["gateway"] = True
        return True

    monkeypatch.setattr(pc, "tcp_open", fake_open)
    monkeypatch.setattr(pc, "stale_camera_portproxy", lambda gateway: (False, []))
    monkeypatch.setattr(pc, "request_iphlpsvc_restart", fake_restart)
    monkeypatch.setattr(pc.time, "sleep", lambda _s: None)
    assert pc.ensure_camera_portproxy(logs.append, wait_s=5, gateway="172.26.128.1") == "fixed"
    assert state["restarted"] == 1 and any("UAC" in line for line in logs)
    assert pc.ensure_camera_portproxy(logs.append, wait_s=5, gateway="172.26.128.1") == "ok"
    monkeypatch.setenv("MECANUM_FIX_PORTPROXY", "0")
    assert pc.ensure_camera_portproxy(logs.append, gateway="172.26.128.1") == "disabled"


def test_pi_coming_up_late_still_fixes(monkeypatch):
    """Log 2026-11-17: lúc mở app tunnel/gateway còn đang lên ⇒ thăm dò Pi 1 lần báo nhầm 'Pi không trả lời'."""
    monkeypatch.setattr(pc, "running_in_wsl", lambda: True)
    monkeypatch.delenv("MECANUM_FIX_PORTPROXY", raising=False)
    import types
    clock = {"t": 0.0}
    fake_time = types.SimpleNamespace(monotonic=lambda: clock["t"],
                                      sleep=lambda s: clock.__setitem__("t", clock["t"] + s))
    monkeypatch.setattr(pc, "time", fake_time)          # chỉ đồng hồ của module này, không phải time toàn cục
    state = {"gateway": False}
    monkeypatch.setattr(pc, "tcp_open",
                        lambda host, port, timeout=1.5: state["gateway"] if host == "172.26.128.1" else clock["t"] >= 20)
    monkeypatch.setattr(pc, "stale_camera_portproxy", lambda gateway: (False, []))
    monkeypatch.setattr(pc, "request_iphlpsvc_restart", lambda: state.__setitem__("gateway", True) or True)
    logs = []
    assert pc.ensure_camera_portproxy(logs.append, wait_s=5, gateway="172.26.128.1", pi_wait_s=60) == "fixed"
    state["gateway"] = False
    monkeypatch.setattr(pc, "tcp_open", lambda host, port, timeout=1.5: False)       # Pi tắt thật
    assert pc.ensure_camera_portproxy(logs.append, gateway="172.26.128.1", pi_wait_s=10) == "pi_down"


def test_stale_portproxy_rule_detected(monkeypatch):
    """Gateway NAT đổi 172.26.128.1 → 172.30.64.1: rule cũ phải bị phát hiện và rebind."""
    fake = ("Address         Port        Address         Port\n"
            "--------------- ----------  --------------- ----------\n"
            "172.26.128.1    8080        192.168.137.67  8080\n"
            "172.26.128.1    2222        192.168.137.67  22\n")
    monkeypatch.setattr(pc, "portproxy_listeners", lambda: [
        ("172.26.128.1", 8080, "192.168.137.67", 8080),
        ("172.26.128.1", 2222, "192.168.137.67", 22),
    ])
    assert pc.stale_camera_portproxy("172.30.64.1")[0] is True
    assert pc.stale_camera_portproxy("172.26.128.1")[0] is False
    assert pc.wsl_subnet("172.30.64.1") == "172.30.64.0/20"


def test_stale_rule_triggers_rebind_not_just_restart(monkeypatch):
    logs = []
    calls = {"rebind": 0, "restart": 0, "gateway": False}
    monkeypatch.setattr(pc, "running_in_wsl", lambda: True)
    monkeypatch.delenv("MECANUM_FIX_PORTPROXY", raising=False)
    monkeypatch.setattr(pc, "tcp_open",
                        lambda host, port, timeout=1.5: calls["gateway"] if host == "172.30.64.1" else True)
    monkeypatch.setattr(pc, "stale_camera_portproxy",
                        lambda gw: (True, [("172.26.128.1", 8080, "192.168.137.67", 8080)]))
    monkeypatch.setattr(pc, "request_portproxy_rebind",
                        lambda gw: calls.__setitem__("rebind", calls["rebind"] + 1) or True)
    monkeypatch.setattr(pc, "request_iphlpsvc_restart",
                        lambda: calls.__setitem__("restart", calls["restart"] + 1) or True)
    monkeypatch.setattr(pc.time, "sleep", lambda _s: None)

    def fake_wait(probe, wait_s, step_s=2.0):
        calls["gateway"] = True
        return True

    monkeypatch.setattr(pc, "wait_for", fake_wait)
    assert pc.ensure_camera_portproxy(logs.append, wait_s=1, gateway="172.30.64.1") == "ok"
    # ensure() checks listener after wait; force a fix by hiding it from the first probe.
    calls["gateway"] = False
    monkeypatch.setattr(pc, "tcp_open", lambda host, port, timeout=1.5: False)
    assert pc.ensure_camera_portproxy(logs.append, wait_s=1, gateway="172.30.64.1") == "failed"
    assert calls["rebind"] >= 1 and calls["restart"] == 0
    assert any("rule portproxy cũ" in line for line in logs)


def test_watcher_limits_uac_prompts_and_dedupes_logs(monkeypatch):
    import threading
    calls, logs = [], []

    class FiveRounds(threading.Event):                  # dừng sau 5 vòng kiểm
        rounds = 0

        def wait(self, timeout=None):
            self.rounds += 1
            if self.rounds >= 5:
                self.set()
            return self.is_set()

    stop = FiveRounds()

    def fake_ensure(log, **kwargs):
        calls.append(1)
        log("cùng một thông báo")
        return "failed"

    monkeypatch.setattr(pc, "ensure_camera_portproxy", fake_ensure)
    pc.watch_camera_portproxy(logs.append, interval_s=0.0, max_fixes=2, stop=stop)
    assert len(calls) == 2 and logs == ["cùng một thông báo"]

def test_windows_installer_is_ascii_only():
    data = pc.INSTALLER.read_bytes()
    assert all(b < 128 for b in data), "installer must be ASCII-only for PowerShell 5.1"
