"""Ctrl+C phải dọn hết launch con (start_new_session) dù dashboard thoát bất thường (2026-11-18)."""
import subprocess

from mecanum_robot import process_groups as pg


def _spawn_group():
    # bash có con sleep: giống "bash -lc ros2 launch …" — cả nhóm phải chết.
    return subprocess.Popen(["/bin/bash", "-c", "sleep 30 & sleep 30; wait"], start_new_session=True)


def test_register_stop_registered_kills_whole_group(tmp_path):
    reg = tmp_path / "groups"
    a, b = _spawn_group(), _spawn_group()
    pg.register(a.pid, "bringup:desktop", reg)
    pg.register(b.pid, "ai voice", reg)
    assert [g for g, _ in pg.registered(reg)] == [a.pid, b.pid]
    assert pg.registered(reg)[1][1] == "ai_voice"
    stopped = pg.stop_registered(reg, sigint_s=1.0, sigterm_s=1.0)
    assert sorted(g for g, _ in stopped) == sorted([a.pid, b.pid])
    assert not pg.group_alive(a.pid) and not pg.group_alive(b.pid)
    assert not reg.exists()
    a.wait(2)
    b.wait(2)


def test_stop_groups_skips_dead_and_own_group(tmp_path):
    import os
    dead = _spawn_group()
    pg.stop_groups([dead.pid], sigint_s=1.0, sigterm_s=1.0)
    dead.wait(2)
    assert pg.stop_groups([dead.pid, os.getpgrp(), 1]) == []      # không tự giết mình / init
    assert pg.registered(tmp_path / "missing") == []


def test_dashboard_stop_launch_always_cleans_registered_group():
    from pathlib import Path
    source = (
        Path(__file__).resolve().parents[1] / "mecanum_robot" / "dashboard.py"
    ).read_text(encoding="utf-8")
    block = source[source.index("    def _stop_launch"):source.index("    def _launch_alive", source.index("    def _stop_launch"))]
    assert "process_groups.stop_named" in block
    assert "process_groups.stop_groups" in block
    assert "if process is None or process.poll() is not None:" not in block


def test_stop_named_kills_group_after_leader_exits(tmp_path):
    """The real failure mode: ros2-launch leader gone, child lifecycle node alive."""
    import subprocess
    reg = tmp_path / "groups"
    leader = subprocess.Popen(
        ["/bin/bash", "-c", "sleep 30 & exit 0"],
        start_new_session=True,
    )
    leader.wait(timeout=2)
    assert pg.group_alive(leader.pid)          # child remains in the leader's group
    pg.register(leader.pid, "dashboard:navigation", reg)
    assert pg.stop_named("dashboard:navigation", reg, sigint_s=0.5, sigterm_s=0.5) == [leader.pid]
    assert not pg.group_alive(leader.pid)
    assert pg.registered(reg) == []


def test_stop_named_removes_only_navigation_group(tmp_path):
    """Stale dashboard:navigation groups must die even after their leader died."""
    reg = tmp_path / "groups"
    nav = _spawn_group()
    other = _spawn_group()
    pg.register(nav.pid, "dashboard:navigation", reg)
    pg.register(other.pid, "dashboard:localization", reg)
    stopped = pg.stop_named("dashboard:navigation", reg, sigint_s=1.0, sigterm_s=1.0)
    assert stopped == [nav.pid]
    assert not pg.group_alive(nav.pid)
    assert pg.group_alive(other.pid)
    assert [name for _pid, name in pg.registered(reg)] == ["dashboard:localization"]
    pg.stop_registered(reg, sigint_s=1.0, sigterm_s=1.0)
    other.wait(2)
