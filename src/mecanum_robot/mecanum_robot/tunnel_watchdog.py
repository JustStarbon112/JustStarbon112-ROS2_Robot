"""Recover the IMU pipeline after a real tunnel outage, without touching RViz.

The link to the Pi runs over an SSH TUN device (``tun0``).  When the tunnel
service restarts it, ``tun0`` is deleted and recreated; the multicast discovery
socket of a long-running node can stay bound to the old interface and the node
never sees the Pi again even though the Pi answers ping and a *new* process
discovers it immediately.

Measured on this robot: the controller re-discovers the Pi by itself within a
few seconds, but ``imu_filter_madgwick`` can stay stuck forever, so the IMU
never comes back.  The fix must be surgical:

* probe the tunnel with **ICMP** (``ping 10.200.0.2``), not with a new TCP
  connection every few seconds.  The TCP probe went through the SSH relay and
  occasionally failed twice in a row even when the tunnel was healthy, which
  caused needless restarts (IMU blinking, RViz 2D closing and reopening);
* require a *real* outage (several consecutive probe failures, longer than
  ``min_outage_s``) before acting;
* when a real outage is confirmed, restart ``imu_filter_madgwick_node``
  **immediately, while the link is still down**.  Madgwick computes ``dt`` from
  message header stamps; if the node stays alive across a multi-second gap it
  integrates one huge ``dt`` on the first sample after recovery, which throws
  the yaw by tens or hundreds of degrees.  The EKF trusts that yaw (the IMU is
  the sole rotation source), so RViz shows the robot spinning/drifting.  A
  filter restarted during the outage has no previous stamp, so the first sample
  after recovery simply initialises it;
* at startup, if ``/imu/data`` has never produced a sample, **skip** that
  immediate restart (ADR-077).  There is no stale ``dt`` to protect and the
  filter may simply still be waiting for its first DDS sample; restarting it
  only delays the first IMU message.  The post-recovery check below still
  forces a restart if the local topic stays silent once the link is back;
* after recovery, still look at the **local** ``/imu/data`` output and restart
  the filter once more only if it is not producing data.  EKF and RViz consume
  local topics, so they recover on their own and are left alone;
* rate-limit restarts so a flapping tunnel cannot turn into a restart loop.
"""

import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from .qos import SENSOR_QOS

PEER = "10.200.0.2"
IMU_PATTERN = "imu_filter_madgwick_node"


def icmp_reachable(timeout_s: float = 1.5) -> bool:
    """Ping the Pi through tun0 without creating any TCP/SSH connection."""
    try:
        result = subprocess.run(
            ["ping", "-n", "-c", "1", "-W", str(max(1, int(timeout_s))), PEER],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=timeout_s + 1.0,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0


class TunnelWatchdog(Node):
    def __init__(self) -> None:
        super().__init__("tunnel_watchdog")
        self.declare_parameter("probe_period_s", 5.0)
        # ICMP is occasionally delayed/dropped while DDS is busy. Require a
        # sustained outage before treating it as a tunnel failure; brief Wi-Fi
        # jitter must not restart the IMU filter and disturb localization.
        self.declare_parameter("down_failures", 4)      # at least 20 s
        self.declare_parameter("up_successes", 2)       # 2 x 5 s = 10 s
        self.declare_parameter("min_outage_s", 15.0)
        self.declare_parameter("settle_s", 5.0)
        self.declare_parameter("imu_stale_s", 6.0)
        self.declare_parameter("restart_cooldown_s", 10.0)

        self.probe_period = float(self.get_parameter("probe_period_s").value)
        self.down_failures = int(self.get_parameter("down_failures").value)
        self.up_successes = int(self.get_parameter("up_successes").value)
        self.min_outage = float(self.get_parameter("min_outage_s").value)
        self.settle_s = float(self.get_parameter("settle_s").value)
        self.imu_stale_s = float(self.get_parameter("imu_stale_s").value)
        self.cooldown_s = float(self.get_parameter("restart_cooldown_s").value)

        self.confirmed_up = True
        self.fail_count = 0
        self.ok_count = 0
        self.down_since = 0.0
        self.recovered_at = 0.0
        self.last_imu = None          # local /imu/data (filter output)
        self.last_restart = 0.0
        self.restarted_this_outage = False

        # Local topic: produced by imu_filter_madgwick on this machine, so a
        # silent topic here means the filter itself is stuck, not the tunnel.
        self.create_subscription(Imu, "/imu/data", self.on_imu, SENSOR_QOS)
        self.create_timer(self.probe_period, self.tick)
        self.get_logger().info(
            "Tunnel watchdog: ICMP probe; xác nhận outage qua 4 lần lỗi liên "
            "tiếp, chỉ restart imu_filter khi đã có mẫu /imu/data (ADR-077)."
        )

    def on_imu(self, _msg) -> None:
        self.last_imu = time.monotonic()

    def restart_imu_filter(self, reason: str, force: bool = False) -> bool:
        now = time.monotonic()
        if not force and now - self.last_restart < self.cooldown_s:
            return False
        self.last_restart = now
        self.get_logger().warning(f"Restart imu_filter ({reason})")
        try:
            subprocess.run(
                ["pkill", "-TERM", "-f", IMU_PATTERN],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=3.0,
            )
        except (OSError, subprocess.SubprocessError):
            pass
        return True

    def tick(self) -> None:
        now = time.monotonic()
        if icmp_reachable():
            self.ok_count += 1
            self.fail_count = 0
        else:
            self.fail_count += 1
            self.ok_count = 0

        if self.confirmed_up and self.fail_count >= self.down_failures:
            self.confirmed_up = False
            self.down_since = now
            if self.last_imu is None:
                # ADR-077: no /imu/data sample yet ⇒ no stale dt to protect.
                # Restarting here only delays the first sample at startup; the
                # post-recovery check still handles a genuinely stuck filter.
                self.get_logger().warning(
                    "Tunnel mất kết nối; chưa có mẫu /imu/data — không restart imu_filter lúc startup."
                )
                self.restarted_this_outage = False
            else:
                self.get_logger().warning(
                    "Tunnel mất kết nối; reset imu_filter ngay (không đụng RViz/EKF)."
                )
                # Restart BEFORE the link comes back.  A filter that lives across the
                # gap integrates one huge dt on the first sample after recovery and
                # throws the yaw by up to 180 deg; a fresh filter just initialises.
                self.restarted_this_outage = self.restart_imu_filter(
                    "tunnel vừa mất; reset trước khi dữ liệu ùa về"
                )
        elif not self.confirmed_up and self.ok_count >= self.up_successes:
            self.confirmed_up = True
            outage = now - self.down_since
            if outage >= self.min_outage:
                self.recovered_at = now
                self.get_logger().info(
                    f"Tunnel đã hồi sau {outage:.0f} s; kiểm tra lại IMU."
                )
            else:
                self.get_logger().info(
                    f"Tunnel nhấp nháy {outage:.0f} s (bỏ qua, không restart)."
                )

        if (
            self.recovered_at
            and self.confirmed_up
            and now - self.recovered_at >= self.settle_s
        ):
            self.recovered_at = 0.0
            if self.last_imu is None or now - self.last_imu >= self.imu_stale_s:
                # The filter may have been started while tun0 was absent and
                # never discover the Pi again; force one restart now that the
                # link is really up.
                self.restart_imu_filter(
                    "/imu/data vẫn đứng yên sau tunnel", force=True
                )
            else:
                self.get_logger().info("IMU đã tự hồi; không cần restart.")
            self.restarted_this_outage = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TunnelWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
