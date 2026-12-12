"""Normalize Pi-origin IMU timestamps to the laptop ROS clock before filtering.

The Pi and laptop are separate ROS hosts. If their system clocks differ,
robot_localization can receive IMU samples stamped in the future or past. Keep
the original /imu/data_raw topic for diagnostics and publish a copy stamped in
laptop time for Madgwick and the EKF. ADR-047: the copy keeps the Pi's sample
spacing (Pi stamp + minimum observed arrival offset) and a 25-deep queue keeps
whole Wi-Fi bursts, instead of stamping every burst sample "now" and keeping 1.
"""

import copy
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# ADR-047: IMU qua Wi-Fi về theo CỤM; depth 1 làm mất ~28 % mẫu (đo 23.5 Hz vào ⇒ 16.9 Hz ra). Giữ cả cụm.
IMU_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=25, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
OFFSET_WINDOW_S = 5.0


class StampMapper:
    """Giờ Pi ⇒ giờ laptop GIỮ khoảng cách mẫu (ADR-047).

    offset = (giờ nhận − giờ Pi) NHỎ NHẤT trong ``OFFSET_WINDOW_S`` gần nhất (= lệch đồng hồ + trễ truyền tối thiểu) ⇒ cụm mẫu tới cùng lúc
    vẫn cách nhau đúng 40 ms như lúc đo (Madgwick tính dt từ timestamp). Kẹp ≤ giờ nhận và tăng dần.
    """

    def __init__(self, window_s: float = OFFSET_WINDOW_S):
        self.window_ns = int(window_s * 1e9)
        self.samples: list = []        # (arrival_ns, delta_ns)
        self.last_out_ns = 0

    def map(self, source_ns: int, arrival_ns: int) -> int:
        delta = arrival_ns - source_ns
        self.samples.append((arrival_ns, delta))
        cutoff = arrival_ns - self.window_ns
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.pop(0)
        offset = min(d for _, d in self.samples)
        out = min(source_ns + offset, arrival_ns)
        out = max(out, self.last_out_ns + 1000)        # luôn tăng (≥ 1 µs)
        self.last_out_ns = out
        return out


class ImuTimestampSync(Node):
    def __init__(self):
        # ADR-012 + đo 2026-11-21: rclpy giữ parameter services (mặc định) thì
        # không khớp publisher IMU Pi qua Discovery Server (0 mẫu/6 s); tắt đi
        # nhận 83 mẫu/6 s. Node này không dùng `ros2 param` ⇒ tắt an toàn.
        super().__init__("imu_timestamp_sync", start_parameter_services=False)
        # Cho Discovery Server đăng ký participant trước khi tạo subscription.
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.publisher = self.create_publisher(Imu, "/imu/data_raw_local", IMU_QOS)
        self.subscription = self.create_subscription(
            Imu, "/imu/data_raw", self.on_imu, IMU_QOS
        )
        self.mapper = StampMapper()
        self.received = 0

    def on_imu(self, source: Imu) -> None:
        now = self.get_clock().now()
        source_stamp_ns = (
            int(source.header.stamp.sec) * 1_000_000_000
            + int(source.header.stamp.nanosec)
        )
        # This is the age/delta observed when the callback runs. It combines
        # host clock offset with one-way transport and callback scheduling
        # delay, so it must not be reported as a pure clock offset.
        arrival_delta_s = (now.nanoseconds - source_stamp_ns) / 1_000_000_000.0
        local = copy.deepcopy(source)
        out_ns = self.mapper.map(source_stamp_ns, now.nanoseconds)
        local.header.stamp.sec, local.header.stamp.nanosec = divmod(out_ns, 1_000_000_000)
        self.publisher.publish(local)
        self.received += 1

        if self.received == 1:
            self.get_logger().info(
                "Nhận IMU; đang chuẩn hóa timestamp theo giờ nhận trên laptop "
                f"(delta timestamp lúc nhận {arrival_delta_s:+.3f} s; gồm cả trễ truyền/xử lý)."
            )
        if delta_needs_warning(arrival_delta_s):
            self.get_logger().warning(
                "Mẫu IMU có delta timestamp lúc laptop nhận là "
                f"{arrival_delta_s:+.3f} s (gồm lệch đồng hồ Pi/laptop, trễ mạng và lịch xử lý); "
                "Madgwick nhận bản sao đóng dấu giờ laptop. "
                "Kiểm tra giờ Pi: ssh quan@10.200.0.2 'timedatectl timesync-status --no-pager'. "
                "Topic /imu/data_raw gốc vẫn được giữ nguyên.",
                throttle_duration_sec=60.0,
            )


# Madgwick/EKF dùng bản đóng dấu giờ laptop nên lệch nhỏ không ảnh hưởng; chỉ cảnh báo khi đủ lớn để đáng xem
# (Pi lệch ~0.1 s giữa hai lần NTP poll là bình thường và trước đây spam log mỗi 10 s).
WARN_DELTA_S = 0.25


def delta_needs_warning(arrival_delta_s: float) -> bool:
    return math.isfinite(arrival_delta_s) and abs(arrival_delta_s) > WARN_DELTA_S


def main(args=None):
    rclpy.init(args=args)
    node = ImuTimestampSync()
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
