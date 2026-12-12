"""ADR-087/088: fallback lifecycle khi Nav2 Humble bỏ qua service_timeout.

ADR-088 hardening: CLI không dùng daemon, retry có deadline, xử lý state
chuyển tiếp, chạy trong thread nền và delay lifecycle manager trong launch.
"""
from __future__ import annotations

import os
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest

pytest.importorskip("PyQt5.QtWidgets")

from lifecycle_msgs.msg import Transition  # noqa: E402

from mecanum_robot import dashboard  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


class _DummyDashboard:
    def __init__(self, alive=True, localization_map="map.yaml"):
        self.alive = alive
        self.localization_map = localization_map
        self._lifecycle_recovery_busy = False

    def _launch_alive(self, role):
        return self.alive

    def _log_lifecycle(self, message):
        pass

    def _ros2_lifecycle(self, args, timeout=8.0):
        return dashboard.Dashboard._ros2_lifecycle(self, args, timeout)

    def _lifecycle_state(self, node):
        return dashboard.Dashboard._lifecycle_state(self, node)

    def _lifecycle_state_direct(self, node):
        return dashboard.Dashboard._lifecycle_state_direct(self, node)

    def _lifecycle_transition_direct(self, node, transition_id):
        return dashboard.Dashboard._lifecycle_transition_direct(self, node, transition_id)


def _fake_subprocess(monkeypatch, states, calls):
    """Trả lifecycle state theo script; ghi lại mọi lệnh để assert."""
    monkeypatch.setattr(dashboard.time, "sleep", lambda _seconds: None)

    def fake_run(cmd, **_kwargs):
        calls.append(list(cmd))
        if cmd[:2] != ["ros2", "lifecycle"]:
            raise AssertionError(f"unexpected command: {cmd}")
        verb = cmd[2]
        if verb == "get":
            node = cmd[3].lstrip("/")
            return SimpleNamespace(stdout=f"{states[node]}\n", stderr="")
        if verb == "set":
            node, transition = cmd[3].lstrip("/"), cmd[4]
            if transition == "configure":
                states[node] = "inactive [2]"
            elif transition == "activate":
                states[node] = "active [3]"
            else:
                raise AssertionError(f"unexpected transition: {transition}")
            return SimpleNamespace(stdout="Transitioning successful\n", stderr="")
        raise AssertionError(f"unexpected lifecycle verb: {verb}")

    monkeypatch.setattr(dashboard.subprocess, "run", fake_run)


def _fake_scripted_subprocess(monkeypatch, sequences, calls):
    """Trả các state theo thứ tự cho sẵn để test trạng thái chuyển tiếp."""
    monkeypatch.setattr(dashboard.time, "sleep", lambda _seconds: None)

    def fake_run(cmd, **_kwargs):
        calls.append(list(cmd))
        verb = cmd[2]
        if verb == "get":
            node = cmd[3].lstrip("/")
            queue = sequences.setdefault(node, [])
            state = queue.pop(0) if queue else "active [3]"
            return SimpleNamespace(stdout=f"{state}\n", stderr="")
        if verb == "set":
            node, transition = cmd[3].lstrip("/"), cmd[4]
            target = "inactive [2]" if transition == "configure" else "active [3]"
            sequences[node] = [target]
            return SimpleNamespace(stdout="Transitioning successful\n", stderr="")
        raise AssertionError(f"unexpected lifecycle verb: {verb}")

    monkeypatch.setattr(dashboard.subprocess, "run", fake_run)


def test_lifecycle_node_lists_match_both_launch_stacks():
    localization_stack = (
        ROOT / "launch" / "localization_stack.launch.py"
    ).read_text(encoding="utf-8")
    navigation_stack = (
        ROOT / "launch" / "navigation_stack.launch.py"
    ).read_text(encoding="utf-8")

    navigation_stack_full = (
        ROOT / "launch" / "navigation.launch.py"
    ).read_text(encoding="utf-8")
    for node in dashboard.LOCALIZATION_LIFECYCLE_NODES:
        assert f'"{node}"' in localization_stack
    for node in dashboard.NAVIGATION_LIFECYCLE_NODES:
        # collision_monitor lives in navigation.launch.py; the 7 Nav2 servers
        # are declared in navigation_stack.launch.py (ADR-090).
        assert f'"{node}"' in navigation_stack or f'"{node}"' in navigation_stack_full
    assert '{"service_timeout": 10.0}' not in localization_stack
    assert '{"service_timeout": 10.0}' not in navigation_stack
    # ADR-088: delay lifecycle manager 3 s để discovery ổn định trước change_state.
    assert "TimerAction(" in localization_stack
    assert "TimerAction(" in navigation_stack
    assert "period=3.0" in localization_stack
    assert "period=3.0" in navigation_stack


def test_collision_monitor_has_one_lifecycle_owner():
    """Two managers for collision_monitor are what raced at startup."""
    nav = (ROOT / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    stack = (ROOT / "launch" / "navigation_stack.launch.py").read_text(encoding="utf-8")
    assert '"collision_monitor"' in stack
    assert "collision_monitor_lifecycle_manager" not in nav
    assert "collision_monitor_lifecycle_manager" not in stack


@pytest.mark.parametrize(
    "role,nodes",
    [
        ("localization", dashboard.LOCALIZATION_LIFECYCLE_NODES),
        ("navigation", dashboard.NAVIGATION_LIFECYCLE_NODES),
    ],
)
def test_recover_promotes_unconfigured_and_inactive_to_active(monkeypatch, role, nodes):
    states = {
        node: ("unconfigured [1]" if i % 2 == 0 else "inactive [2]")
        for i, node in enumerate(nodes)
    }
    initial_states = dict(states)
    calls = []
    _fake_subprocess(monkeypatch, states, calls)

    dummy = _DummyDashboard()
    recovered, failed = dashboard.Dashboard._recover_lifecycle_nodes(
        dummy, role, nodes, "map.yaml"
    )

    assert recovered == list(nodes)
    assert failed == []
    assert all(state == "active [3]" for state in states.values())
    set_calls = [cmd for cmd in calls if cmd[2] == "set"]
    expected_sets = sum(
        2 if state.startswith("unconfigured") else 1
        for state in initial_states.values()
    )
    assert len(set_calls) == expected_sets
    # ADR-088: mọi lệnh lifecycle CLI đều tắt daemon và chủ động chờ discovery.
    assert calls
    assert all("--no-daemon" in cmd for cmd in calls)
    assert all("--spin-time" in cmd and "2" in cmd for cmd in calls)


def test_recover_waits_for_transitional_states(monkeypatch):
    sequences = {
        "map_server": ["configuring [10]", "inactive [2]"],
        "amcl": ["activating [13]", "inactive [2]"],
    }
    calls = []
    _fake_scripted_subprocess(monkeypatch, sequences, calls)

    dummy = _DummyDashboard()
    recovered, failed = dashboard.Dashboard._recover_lifecycle_nodes(
        dummy, "localization", dashboard.LOCALIZATION_LIFECYCLE_NODES, "map.yaml"
    )

    assert recovered == list(dashboard.LOCALIZATION_LIFECYCLE_NODES)
    assert failed == []
    set_calls = [cmd for cmd in calls if cmd[2] == "set"]
    assert [cmd[4] for cmd in set_calls] == ["activate", "activate"]


def test_recover_does_nothing_when_launch_dead_or_map_changed(monkeypatch):
    def forbidden(*_args, **_kwargs):
        raise AssertionError("không được gọi ros2 khi launch đã tắt hoặc map đổi")

    monkeypatch.setattr(dashboard.subprocess, "run", forbidden)

    dead = _DummyDashboard(alive=False)
    assert dashboard.Dashboard._recover_lifecycle_nodes(
        dead, "localization", dashboard.LOCALIZATION_LIFECYCLE_NODES, "map.yaml"
    ) == ([], [])

    wrong_map = _DummyDashboard(alive=True, localization_map="other.yaml")
    assert dashboard.Dashboard._recover_lifecycle_nodes(
        wrong_map, "localization", dashboard.LOCALIZATION_LIFECYCLE_NODES, "map.yaml"
    ) == ([], [])


def test_recover_skips_nodes_already_active(monkeypatch):
    states = {node: "active [3]" for node in dashboard.LOCALIZATION_LIFECYCLE_NODES}
    calls = []
    _fake_subprocess(monkeypatch, states, calls)

    dummy = _DummyDashboard()
    recovered, failed = dashboard.Dashboard._recover_lifecycle_nodes(
        dummy, "localization", dashboard.LOCALIZATION_LIFECYCLE_NODES, "map.yaml"
    )

    assert recovered == []
    assert failed == []
    assert not [cmd for cmd in calls if cmd[2] == "set"]


class _DirectRos:
    """Giả participant rclpy của dashboard: trả state id và nhận transition."""

    def __init__(self, states):
        self.states = states

    def lifecycle_state_id(self, name, timeout=4.0):
        return self.states[name]

    def lifecycle_transition(self, name, transition_id, timeout=10.0):
        if transition_id == Transition.TRANSITION_CONFIGURE:
            self.states[name] = 2
        elif transition_id == Transition.TRANSITION_ACTIVATE:
            self.states[name] = 3
        else:
            return False
        return True


def test_recover_prefers_dashboard_rclpy_clients_over_cli(monkeypatch):
    """ADR-090: CLI Node not found không còn chặn fallback."""
    nodes = dashboard.LOCALIZATION_LIFECYCLE_NODES
    states = {node: 1 for node in nodes}

    def forbidden(*_args, **_kwargs):
        raise AssertionError("không được gọi ros2 lifecycle khi client rclpy dùng được")

    monkeypatch.setattr(dashboard.subprocess, "run", forbidden)

    dummy = _DummyDashboard()
    dummy.ros = _DirectRos(states)
    recovered, failed = dashboard.Dashboard._recover_lifecycle_nodes(
        dummy, "localization", nodes, "map.yaml"
    )

    assert recovered == list(nodes)
    assert failed == []
    assert all(state == 3 for state in states.values())


def test_dashboard_schedules_retry_and_async_recovery():
    source = (
        ROOT / "mecanum_robot" / "dashboard.py"
    ).read_text(encoding="utf-8")
    # ADR-128: chờ manager configure xong; fallback 25 s cũ gây race.
    # ADR-148: lần đầu vẫn 60 s; các lần cứu lại cách xa hơn một lượt recover dài nhất (≤ 90 s).
    assert dashboard.NAVIGATION_RECOVERY_DELAYS_MS == (60000, 150000, 240000, 330000, 420000)
    assert dashboard.NAVIGATION_RECOVERY_MAX_ATTEMPTS == len(dashboard.NAVIGATION_RECOVERY_DELAYS_MS)
    assert "for delay_ms in NAVIGATION_RECOVERY_DELAYS_MS:" in source
    assert "QTimer.singleShot(delay_ms, self._check_navigation_health)" in source
    assert "QTimer.singleShot(25000, self._check_navigation_health)" not in source
    assert "Collision Monitor is a separate lifecycle manager" in source
    assert "def _run_lifecycle_recovery_async" in source
    assert "threading.Thread(" in source
    assert "lifecycle_recovery_done = pyqtSignal(" in source
    assert "self.lifecycle_recovery_done.connect(self._on_lifecycle_recovery_done)" in source
    assert "self.lifecycle_recovery_done.emit(" in source
    assert "--no-daemon" in source
    assert "--spin-time" in source


def test_health_check_runs_even_when_nav_action_is_ready():
    """bt_navigator ready does not prove collision_monitor active."""
    class Dummy:
        nav2_action_ready = True
        nav_map_combo = type("Combo", (), {"currentData": lambda self: None})()

        def __init__(self):
            self.calls = []

        def _launch_alive(self, role):
            return role == "navigation"

        def _run_lifecycle_recovery_async(self, role, nodes):
            self.calls.append((role, tuple(nodes)))

    dummy = Dummy()
    dashboard.Dashboard._check_navigation_health(dummy)
    assert dummy.calls and dummy.calls[0][0] == "navigation"
    assert "collision_monitor" in dummy.calls[0][1]


def test_recovery_budget_scales_with_node_count():
    """ADR-148: 18 s cố định chỉ kịp 3/8 node khi mỗi activate mất 5-6 s."""
    assert dashboard.lifecycle_recovery_budget_s(2) == 20.0
    assert dashboard.lifecycle_recovery_budget_s(8) == 80.0
    assert dashboard.lifecycle_recovery_budget_s(20) == 90.0
    assert dashboard.lifecycle_recovery_budget_s(1) == 18.0


def test_all_eight_nav2_nodes_recovered_when_each_activate_takes_6s(monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr(dashboard.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(dashboard.time, "sleep", lambda dt: clock.__setitem__(0, clock[0] + dt))
    states = {n: "inactive [2]" for n in dashboard.NAVIGATION_LIFECYCLE_NODES}

    class Slow(_DummyDashboard):
        def _lifecycle_state_direct(self, node):
            return states[node]

        def _lifecycle_transition_direct(self, node, transition_id):
            clock[0] += 6.0                       # phản hồi change_state chậm như log 19:15
            states[node] = "active [3]"
            return True

    recovered, failed = dashboard.Dashboard._recover_lifecycle_nodes(
        Slow(), "navigation", dashboard.NAVIGATION_LIFECYCLE_NODES)
    assert failed == []
    assert recovered == list(dashboard.NAVIGATION_LIFECYCLE_NODES)


class _NavHealth:
    nav_map_combo = type("Combo", (), {"currentData": lambda self: None})()

    def __init__(self, attempts=0, failed=None, busy=False):
        self._navigation_recovery_attempts = attempts
        self._navigation_recovery_failed = failed or []
        self._lifecycle_recovery_scheduled = busy
        self.calls = []

    def _launch_alive(self, role):
        return role == "navigation"

    def _run_lifecycle_recovery_async(self, role, nodes):
        self.calls.append(role)


def test_retry_only_while_nodes_still_inactive_and_max_attempts():
    d = _NavHealth(attempts=1, failed=["bt_navigator"])
    dashboard.Dashboard._check_navigation_health(d)
    assert d.calls == ["navigation"] and d._navigation_recovery_attempts == 2
    d = _NavHealth(attempts=1, failed=[])
    dashboard.Dashboard._check_navigation_health(d)
    assert d.calls == []
    d = _NavHealth(attempts=dashboard.NAVIGATION_RECOVERY_MAX_ATTEMPTS, failed=["bt_navigator"])
    dashboard.Dashboard._check_navigation_health(d)
    assert d.calls == []
    d = _NavHealth(attempts=1, failed=["bt_navigator"], busy=True)
    dashboard.Dashboard._check_navigation_health(d)
    assert d.calls == [] and d._navigation_recovery_attempts == 1


class _NavHealthTargets(_NavHealth):
    def _run_lifecycle_recovery_async(self, role, nodes):
        self.calls.append(tuple(nodes))


def test_first_pass_checks_all_nodes_retry_only_failed_in_nav2_order():
    """ADR-149: lượt sau chỉ cứu node còn lỗi, giữ thứ tự Nav2."""
    d = _NavHealthTargets(attempts=0)
    dashboard.Dashboard._check_navigation_health(d)
    assert d.calls == [dashboard.NAVIGATION_LIFECYCLE_NODES]
    d = _NavHealthTargets(attempts=1, failed=["collision_monitor", "velocity_smoother"])
    dashboard.Dashboard._check_navigation_health(d)
    assert d.calls == [("velocity_smoother", "collision_monitor")]


def test_recovery_targets_fall_back_to_full_list():
    assert dashboard.navigation_recovery_targets([]) == dashboard.NAVIGATION_LIFECYCLE_NODES
    assert dashboard.navigation_recovery_targets(["unknown_node"]) == dashboard.NAVIGATION_LIFECYCLE_NODES


class _Label:
    def __init__(self):
        self.text = ""


class _DoneDummy:
    def __init__(self):
        self.nav_status = _Label()
        self.messages = []

    def _set_status_label(self, label, text, color):
        label.text = text

    def statusBar(self):
        outer = self

        class _Bar:
            def showMessage(self, msg, _ms=0):
                outer.messages.append(msg)
        return _Bar()


def test_nav_label_shows_progress_then_ready():
    d = _DoneDummy()
    dashboard.Dashboard._on_lifecycle_recovery_done(
        d, "navigation", ["bt_navigator"], [("collision_monitor", "deadline")])
    assert "7/8" in d.nav_status.text and "collision_monitor" in d.nav_status.text
    assert d._navigation_recovery_failed == ["collision_monitor"]
    dashboard.Dashboard._on_lifecycle_recovery_done(d, "navigation", ["collision_monitor"], [])
    assert "sẵn sàng" in d.nav_status.text and "8/8" in d.nav_status.text
    assert d._navigation_recovery_failed == []
