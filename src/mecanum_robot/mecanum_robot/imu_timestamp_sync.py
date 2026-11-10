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
        offset_s = (now.nanoseconds - source_stamp_ns) / 1_000_000_000.0
        local = copy.deepcopy(source)
        local.header.stamp = now.to_msg()
        self.publisher.publish(local)
        self.received += 1

        if self.received == 1:
            self.get_logger().info(
                "Nhận IMU; đang chuẩn hóa timestamp theo đồng hồ laptop "
                f"(lệch nguồn→laptop khoảng {offset_s:+.3f} s)."
            )
        if math.isfinite(offset_s) and abs(offset_s) > 0.10:
            self.get_logger().warning(
                "Clock Pi/laptop lệch "
                f"{offset_s:+.3f} s; Madgwick nhận bản sao IMU đã đóng dấu giờ laptop. "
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
