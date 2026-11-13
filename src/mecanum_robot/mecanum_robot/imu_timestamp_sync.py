"""Normalize Pi-origin IMU timestamps to the laptop ROS clock before filtering.

The Pi and laptop are separate ROS hosts. If their system clocks differ,
robot_localization can receive IMU samples stamped in the future or past. Keep
the original /imu/data_raw topic for diagnostics and publish a copy stamped at
laptop receipt time for Madgwick and the EKF. A depth-one sensor QoS prevents
stale samples from accumulating across the network tunnel.
"""

import copy
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from .qos import SENSOR_QOS


class ImuTimestampSync(Node):
    def __init__(self):
        super().__init__("imu_timestamp_sync")
        self.publisher = self.create_publisher(Imu, "/imu/data_raw_local", SENSOR_QOS)
        self.subscription = self.create_subscription(
            Imu, "/imu/data_raw", self.on_imu, SENSOR_QOS
        )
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
        local.header.stamp = now.to_msg()
        self.publisher.publish(local)
        self.received += 1

        if self.received == 1:
            self.get_logger().info(
                "Nhận IMU; đang chuẩn hóa timestamp theo giờ nhận trên laptop "
                f"(delta timestamp lúc nhận {arrival_delta_s:+.3f} s; gồm cả trễ truyền/xử lý)."
            )
        if math.isfinite(arrival_delta_s) and abs(arrival_delta_s) > 0.10:
            self.get_logger().warning(
                "Mẫu IMU có delta timestamp lúc laptop nhận là "
                f"{arrival_delta_s:+.3f} s (gồm lệch đồng hồ Pi/laptop, trễ mạng và lịch xử lý); "
                "Madgwick nhận bản sao đóng dấu giờ laptop. "
                "Topic /imu/data_raw gốc vẫn được giữ nguyên.",
                throttle_duration_sec=10.0,
            )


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
