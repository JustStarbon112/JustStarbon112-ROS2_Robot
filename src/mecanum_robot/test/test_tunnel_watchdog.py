"""ADR-077: watchdog chỉ restart imu_filter khi đã có mẫu /imu/data.

Log 2026-11-28 01:02: tunnel vừa mất lúc Madgwick còn chưa nhận mẫu đầu tiên,
watchdog vẫn pkill/restart filter ⇒ IMU vào muộn thêm ~6 s. Không có stale dt
để bảo vệ trong trường hợp đó; bước kiểm tra sau recovery vẫn xử lý filter kẹt.
"""
import os
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
os.environ.setdefault("ROS_DOMAIN_ID", "88")
for key in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "FASTRTPS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)

import pytest


@pytest.fixture
def watchdog(monkeypatch):
    import rclpy
    from mecanum_robot import tunnel_watchdog as tw

    rclpy.init()
    node = tw.TunnelWatchdog()
    try:
        yield tw, node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_startup_outage_without_imu_skips_immediate_restart(watchdog, monkeypatch):
    tw, node = watchdog
    clock = [1000.0]
    reachable = [False]
    restarts = []
    monkeypatch.setattr(tw, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(tw, "icmp_reachable", lambda: reachable[0])
    monkeypatch.setattr(
        tw.TunnelWatchdog,
        "restart_imu_filter",
        lambda self, reason, force=False: restarts.append((reason, force)) or True,
    )

    for _ in range(4):
        node.tick()
        clock[0] += 5.0

    assert node.confirmed_up is False
    assert node.last_imu is None
    assert restarts == []


def test_outage_after_first_imu_still_restarts_immediately(watchdog, monkeypatch):
    tw, node = watchdog
    clock = [1000.0]
    reachable = [False]
    restarts = []
    monkeypatch.setattr(tw, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(tw, "icmp_reachable", lambda: reachable[0])
    monkeypatch.setattr(
        tw.TunnelWatchdog,
        "restart_imu_filter",
        lambda self, reason, force=False: restarts.append((reason, force)) or True,
    )
    node.on_imu(None)

    for _ in range(4):
        node.tick()
        clock[0] += 5.0

    assert restarts == [("tunnel vừa mất; reset trước khi dữ liệu ùa về", False)]


def test_startup_outage_still_force_restarts_if_imu_stays_silent(watchdog, monkeypatch):
    tw, node = watchdog
    clock = [1000.0]
    reachable = [False]
    restarts = []
    monkeypatch.setattr(tw, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(tw, "icmp_reachable", lambda: reachable[0])
    monkeypatch.setattr(
        tw.TunnelWatchdog,
        "restart_imu_filter",
        lambda self, reason, force=False: restarts.append((reason, force)) or True,
    )

    for _ in range(4):          # 4 lần ping fail ⇒ xác nhận outage
        node.tick()
        clock[0] += 5.0
    assert restarts == []

    reachable[0] = True
    node.tick()                 # ok_count = 1
    clock[0] += 10.0
    node.tick()                 # ok_count = 2, outage = 15 s ⇒ recovered_at
    assert node.confirmed_up is True
    assert node.recovered_at > 0
    assert restarts == []

    clock[0] += 5.0
    node.tick()                 # settle_s = 5 s, vẫn chưa có /imu/data ⇒ force restart
    assert restarts == [("/imu/data vẫn đứng yên sau tunnel", True)]
