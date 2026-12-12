"""ADR-048: node "con mắt đối chiếu bản đồ" — LiDAR + camera depth + YOLO so với ``/map`` đã có ⇒ vật cản MỚI đã xác nhận.

Vào: ``/map`` (map_server khi AMCL, hoặc SLAM), ``/scan/local``, ``/camera/points_3d`` (base_link), ``/scene/obstacles`` (base_link), ``/plan``, TF.
Ra (5 Hz):
- ``/perception/new_obstacles_map``  OccupancyGrid khung map (100 = vật mới) ⇒ StaticLayer ``new_obstacles_layer`` của global costmap Nav2.
- ``/perception/path_status``        JSON: lộ trình 3 m phía trước còn trống không, vật chặn cách bao xa, nguồn (LiDAR / camera).
- ``/perception/new_obstacles_markers`` ô đỏ cho RViz.
Chỉ chạy khi launch ``map_change:=true`` (mặc định tắt — luật 4).
"""
from __future__ import annotations

import json
import time

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from mecanum_robot.imu_fusion import motion_quality

from .map_change import MapChangeFilter, scan_points_xy, transform_xy, yaw_matrix

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)


def cloud_xyz(msg: PointCloud2) -> np.ndarray:
    step = max(3, int(msg.point_step) // 4)
    try:
        return np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(-1, step)[:, :3].astype(np.float64)
    except ValueError:
        return np.zeros((0, 3))


class MapChangeNode(Node):
    def __init__(self):
        super().__init__("map_change")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.filter = None
        self.map_msg = None
        self.map_key = None
        self.plan = np.zeros((0, 2))
        # ADR-058: giảm trọng số camera/YOLO khi IMU báo robot quay nhanh/cũ.
        # Mặc định TẮT; LiDAR vẫn là nguồn chính và không bị giảm.
        self.declare_parameter("imu_weighting_enabled", False)
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("max_imu_age_s", 0.20)
        self.declare_parameter("gyro_full_confidence_rad_s", 0.15)
        self.declare_parameter("gyro_zero_confidence_rad_s", 0.80)
        self.declare_parameter("speed_full_confidence_mps", 0.10)
        self.declare_parameter("speed_zero_confidence_mps", 0.35)
        self.declare_parameter("min_camera_scale", 0.25)
        self.imu_weighting_enabled = bool(self.get_parameter("imu_weighting_enabled").value)
        # Chỉ được giảm trọng số camera, không bao giờ tăng quá baseline 1.0.
        self.min_camera_scale = max(
            0.0, min(1.0, float(self.get_parameter("min_camera_scale").value))
        )
        self.latest_imu_gyro = 0.0
        self.latest_imu_time = 0.0
        self.latest_odom_speed = 0.0
        self.latest_odom_time = 0.0
        self.camera_scale = 1.0
        self.motion_quality = 1.0
        if self.imu_weighting_enabled:
            self.create_subscription(
                Imu, str(self.get_parameter("imu_topic").value), self.on_imu, qos_profile_sensor_data
            )
            self.create_subscription(
                Odometry, str(self.get_parameter("odom_topic").value), self.on_odom,
                qos_profile_sensor_data
            )
        self.grid_pub = self.create_publisher(OccupancyGrid, "/perception/new_obstacles_map", LATCHED)
        self.status_pub = self.create_publisher(String, "/perception/path_status", RELIABLE)
        self.marker_pub = self.create_publisher(MarkerArray, "/perception/new_obstacles_markers", RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(LaserScan, "/scan/local", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/camera/points_3d", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/scene/obstacles", self.on_yolo, qos_profile_sensor_data)
        self.create_subscription(Path, "/plan", self.on_plan, RELIABLE)
        self.last_signature = None
        self.last_status = None
        self.create_timer(0.2, self.publish)
        self.get_logger().info("Đối chiếu bản đồ (ADR-048): LiDAR + camera depth + YOLO ⇒ vật cản mới xác nhận ⇒ Nav2")

    # ---------------------------------------------------------------- vào
    def on_imu(self, msg: Imu) -> None:
        gz = float(msg.angular_velocity.z)
        if np.isfinite(gz):
            self.latest_imu_gyro = gz
            self.latest_imu_time = time.monotonic()

    def on_odom(self, msg: Odometry) -> None:
        t = msg.twist.twist
        self.latest_odom_speed = float(np.hypot(t.linear.x, t.linear.y))
        self.latest_odom_time = time.monotonic()

    def _refresh_camera_scale(self) -> float:
        if not self.imu_weighting_enabled:
            self.camera_scale = 1.0
            self.motion_quality = 1.0
            return 1.0
        now = time.monotonic()
        imu_age = now - self.latest_imu_time if self.latest_imu_time else None
        odom_age = now - self.latest_odom_time if self.latest_odom_time else None
        quality = motion_quality(
            self.latest_imu_gyro,
            0.0,
            self.latest_odom_speed,
            imu_age,
            max_imu_age_s=float(self.get_parameter("max_imu_age_s").value),
            gyro_full_confidence_rad_s=float(self.get_parameter("gyro_full_confidence_rad_s").value),
            gyro_zero_confidence_rad_s=float(self.get_parameter("gyro_zero_confidence_rad_s").value),
            speed_full_confidence_mps=float(self.get_parameter("speed_full_confidence_mps").value),
            speed_zero_confidence_mps=float(self.get_parameter("speed_zero_confidence_mps").value),
        )
        if odom_age is None or odom_age > float(self.get_parameter("max_imu_age_s").value):
            quality = min(quality, 0.0)
        self.motion_quality = float(quality)
        self.camera_scale = self.min_camera_scale + (1.0 - self.min_camera_scale) * float(quality)
        return self.camera_scale

    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        key = (info.width, info.height, round(info.resolution, 4), round(info.origin.position.x, 3), round(info.origin.position.y, 3))
        if self.filter is not None and self.map_msg is not None and key == self.map_key:
            # map SLAM cập nhật cùng khung: làm mới vùng cho phép, giữ chứng cứ
            fresh = MapChangeFilter(msg.data, info.width, info.height, info.resolution,
                                    (info.origin.position.x, info.origin.position.y))
            fresh.lidar, fresh.camera = self.filter.lidar, self.filter.camera
            self.filter = fresh
        else:
            self.filter = MapChangeFilter(msg.data, info.width, info.height, info.resolution,
                                          (info.origin.position.x, info.origin.position.y))
        self.map_msg, self.map_key = msg, key

    def matrix(self, target: str, source: str):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, Time())
        except Exception:  # noqa: BLE001 — chưa định vị (chưa có map→odom)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return yaw_matrix(t.x, t.y, t.z, q.x, q.y, q.z, q.w)

    def on_scan(self, msg: LaserScan) -> None:
        if self.filter is None:
            return
        T = self.matrix(self.map_msg.header.frame_id or "map", msg.header.frame_id or "laser")
        if T is None:
            return
        origin, pts = scan_points_xy(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, T,
                                     self.filter.p.max_range_m)
        self.filter.add_lidar(origin, pts)

    def on_depth(self, msg: PointCloud2) -> None:
        if self.filter is None:
            return
        frame = self.map_msg.header.frame_id or "map"
        T = self.matrix(frame, msg.header.frame_id or "base_link")
        Tc = self.matrix(frame, "camera_link")
        if T is None:
            return
        xyz = cloud_xyz(msg)
        xyz = xyz[(xyz[:, 2] >= 0.08) & (xyz[:, 2] <= 0.60)] if xyz.size else xyz
        cam_xy = Tc[:2, 3] if Tc is not None else T[:2, 3]
        self.filter.add_depth(cam_xy, transform_xy(xyz, T), scale=self._refresh_camera_scale())

    def on_yolo(self, msg: PointCloud2) -> None:
        if self.filter is None:
            return
        T = self.matrix(self.map_msg.header.frame_id or "map", msg.header.frame_id or "base_link")
        if T is not None:
            self.filter.add_yolo(transform_xy(cloud_xyz(msg), T), scale=self._refresh_camera_scale())

    def on_plan(self, msg: Path) -> None:
        self.plan = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses], dtype=np.float64).reshape(-1, 2)

    # ---------------------------------------------------------------- ra
    def publish(self) -> None:
        if self.filter is None:
            return
        self.filter.decay_step()
        values = self.filter.grid_values()
        signature = hash(values.tobytes())
        if signature != self.last_signature:
            self.last_signature = signature
            grid = OccupancyGrid()
            grid.header.frame_id = self.map_msg.header.frame_id or "map"
            grid.header.stamp = self.get_clock().now().to_msg()
            grid.info = self.map_msg.info
            grid.data = values.reshape(-1).tolist()
            self.grid_pub.publish(grid)
            self.publish_markers(values)
        T = self.matrix(self.map_msg.header.frame_id or "map", "base_footprint")
        robot = (T[0, 3], T[1, 3]) if T is not None else (0.0, 0.0)
        status = self.filter.path_status(self.plan, robot)
        status["new_obstacle_cells"] = int(np.count_nonzero(values))
        status["localized"] = T is not None
        status["localized_ok"] = bool(self.filter.localized_ok)
        status["map_match"] = round(float(self.filter.last_match), 2)
        status["imu_weighting"] = self.imu_weighting_enabled
        status["motion_quality"] = round(float(self.motion_quality), 3)
        status["camera_scale"] = round(float(self.camera_scale), 3)
        status["time"] = time.time()
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def publish_markers(self, values: np.ndarray) -> None:
        rr, cc = np.nonzero(values.reshape(self.filter.h, self.filter.w))
        m = Marker()
        m.header.frame_id = self.map_msg.header.frame_id or "map"
        m.ns, m.id, m.type = "new_obstacles", 0, Marker.CUBE_LIST
        m.action = Marker.ADD if rr.size else Marker.DELETE
        m.scale.x = m.scale.y = self.filter.res
        m.scale.z = 0.02
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.1, 0.1, 0.9
        from geometry_msgs.msg import Point
        m.points = [Point(x=float(self.filter.ox + (c + 0.5) * self.filter.res), y=float(self.filter.oy + (r + 0.5) * self.filter.res),
                          z=0.02) for r, c in zip(rr, cc)]
        self.marker_pub.publish(MarkerArray(markers=[m]))


def main(args=None):
    rclpy.init(args=args)
    node = MapChangeNode()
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
