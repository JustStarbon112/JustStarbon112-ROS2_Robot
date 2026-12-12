"""Kích octomap_server (chế độ xem, ADR-029) phát voxel của bản đồ 3D vừa nạp từ file.

octomap_server Humble chỉ phát (``publishAll``) sau khi chèn một đám mây; lần phát lúc khởi động xảy ra TRƯỚC khi nạp
``octomap_path`` ⇒ "octree is empty". Gửi 1 điểm ở z = 5 m (ngoài ``point_cloud_max_z`` 0.7 ⇒ bị lọc, bản đồ không đổi)
tới topic cloud riêng của chế độ xem cho tới khi thấy ``/octomap_point_cloud_centers`` (latch) rồi thoát.
"""
from __future__ import annotations

import sys
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

KICK_Z_M = 5.0


def kick_cloud(frame: str = "map") -> PointCloud2:
    m = PointCloud2()
    m.header.frame_id = frame
    m.height, m.width = 1, 1
    m.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, c in enumerate("xyz")]
    m.point_step = m.row_step = 12
    m.is_dense = True
    m.data = np.array([[0.0, 0.0, KICK_Z_M]], np.float32).tobytes()
    return m


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = rclpy.create_node("octomap_view_kick")
    pub = node.create_publisher(PointCloud2, "/octomap_view/cloud_unused", 1)
    done = {}
    node.create_subscription(PointCloud2, "/octomap_point_cloud_centers", lambda msg: done.setdefault("n", msg.width),
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    msg = kick_cloud()
    deadline = time.monotonic() + 60.0
    while rclpy.ok() and "n" not in done and time.monotonic() < deadline:
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=1.0)
    node.get_logger().info(f"Bản đồ 3D đã lưu: {done.get('n', 0)} voxel" if done
                           else "octomap_view chưa phát voxel sau 60 s")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
