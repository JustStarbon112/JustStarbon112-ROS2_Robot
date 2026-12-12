"""ADR-079/080: node gộp vật cản 3D camera+LiDAR vào bản đồ SLAM đang vẽ.

Chỉ chạy khi launch `camera_3d.launch.py slam_voxel:=true` (mặc định false).
Vào: `/map` từ SLAM, `/scan/local`, `/camera/points_3d`, `/scene` (mask người),
`/imu/data` + `/odom` (giảm trọng số camera theo ADR-058), TF map→base_link.
Ra: `/slam/voxel_projected_map` (OccupancyGrid latched, map gốc + ô xác nhận),
`/slam/voxel_projected_cloud` (PointCloud2 base_link: tâm voxel thật cho Nav2
VoxelLayer global, ADR-080) và marker RViz. Không publish map→odom, không
costmap, không lệnh điều khiển.
"""
from __future__ import annotations

import json
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

from mecanum_robot.imu_fusion import motion_quality

from .map_change import ChangeParams, yaw_matrix
from .slam_voxel_fusion import SlamVoxelFusion, SlamVoxelParams, cloud_xyz

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)


def make_cloud(points, frame: str, stamp) -> PointCloud2:
    """Nx3 → PointCloud2 xyz (không phụ thuộc ros2_numpy)."""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate("xyz")]
    return PointCloud2(
        header=Header(frame_id=frame, stamp=stamp),
        height=1, width=int(pts.shape[0]), fields=fields,
        point_step=12, row_step=12 * int(pts.shape[0]),
        data=pts.tobytes(), is_bigendian=False, is_dense=True,
    )


class SlamVoxelFusionNode(Node):
    def __init__(self):
        super().__init__("slam_voxel")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.fusion: SlamVoxelFusion | None = None
        self.map_msg: OccupancyGrid | None = None
        self.last_signature = None

        def fparam(name: str, default: float) -> float:
            self.declare_parameter(name, float(default))
            return float(self.get_parameter(name).value)

        def iparam(name: str, default: int) -> int:
            self.declare_parameter(name, int(default))
            return int(self.get_parameter(name).value)

        self.declare_parameter("imu_weighting_enabled", False)
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("odom_topic", "/odom")
        self.max_imu_age_s = fparam("max_imu_age_s", 0.20)
        self.gyro_full_confidence_rad_s = fparam("gyro_full_confidence_rad_s", 0.15)
        self.gyro_zero_confidence_rad_s = fparam("gyro_zero_confidence_rad_s", 0.80)
        self.speed_full_confidence_mps = fparam("speed_full_confidence_mps", 0.10)
        self.speed_zero_confidence_mps = fparam("speed_zero_confidence_mps", 0.35)
        self.imu_weighting_enabled = bool(self.get_parameter("imu_weighting_enabled").value)
        self.min_camera_scale = max(0.0, min(1.0, fparam("min_camera_scale", 0.25)))
        self.latest_imu_gyro = 0.0
        self.latest_imu_time = 0.0
        self.latest_odom_speed = 0.0
        self.latest_odom_time = 0.0
        self.camera_scale = 1.0
        if self.imu_weighting_enabled:
            self.create_subscription(
                Imu, str(self.get_parameter("imu_topic").value), self.on_imu, qos_profile_sensor_data
            )
            self.create_subscription(
                Odometry, str(self.get_parameter("odom_topic").value), self.on_odom,
                qos_profile_sensor_data,
            )

        change = ChangeParams(
            w_lidar=fparam("w_lidar", 0.9),
            w_depth=fparam("w_depth", 0.7),
            clear=fparam("clear", 0.35),
            confirm=fparam("confirm", 1.5),
            max_range_m=fparam("max_range_m", 4.0),
            wall_margin=iparam("wall_margin", 2),
            min_match=fparam("min_match", 0.6),
            decay=fparam("decay", 0.0),
        )
        self.params = SlamVoxelParams(
            z_min_m=fparam("z_min_m", 0.08),
            z_max_m=fparam("z_max_m", 0.60),
            z_resolution_m=fparam("z_resolution_m", 0.05),
            z_voxels=iparam("z_voxels", 12),
            origin_z_m=fparam("origin_z_m", 0.0),
            lidar_z_m=fparam("lidar_z_m", 0.20),
            voxel_confirm_m=fparam("voxel_confirm_m", 0.8),
            person_radius_m=fparam("person_radius_m", 0.35),
            change=change,
        )

        # ADR-080: cloud ra cho global VoxelLayer; không latched để plugin luôn thấy dữ liệu mới.
        self.declare_parameter("publish_confirmed_cloud", True)
        self.publish_confirmed_cloud = bool(self.get_parameter("publish_confirmed_cloud").value)
        self.cloud_max_range_m = fparam("cloud_max_range_m", 2.0)
        self.max_cloud_points = iparam("max_cloud_points", 2000)

        self.grid_pub = self.create_publisher(OccupancyGrid, "/slam/voxel_projected_map", LATCHED)
        self.cloud_pub = self.create_publisher(PointCloud2, "/slam/voxel_projected_cloud",
                                               qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(MarkerArray, "/slam/voxel_projected_markers", RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(LaserScan, "/scan/local", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/camera/points_3d", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(String, "/scene", self.on_scene, RELIABLE)
        self.create_timer(0.2, self.publish)  # 5 Hz cho map + cloud
        self.get_logger().info("ADR-079/080: gộp vật cản 3D → map SLAM + cloud xác nhận (opt-in); chờ /map")

    # -----------------------------------------------------------------helpers
    def matrix(self, target: str, source: str):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, Time())
        except Exception:  # noqa: BLE001 — TF chưa sẵn thì bỏ khung này
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return yaw_matrix(t.x, t.y, t.z, q.x, q.y, q.z, q.w)

    def frame(self) -> str:
        return self.map_msg.header.frame_id or "map" if self.map_msg is not None else "map"

    def on_imu(self, msg: Imu) -> None:
        gz = float(msg.angular_velocity.z)
        if np.isfinite(gz):
            self.latest_imu_gyro = gz
            self.latest_imu_time = time.monotonic()

    def on_odom(self, msg: Odometry) -> None:
        twist = msg.twist.twist
        self.latest_odom_speed = float(np.hypot(twist.linear.x, twist.linear.y))
        self.latest_odom_time = time.monotonic()

    def _refresh_camera_scale(self) -> float:
        """ADR-058: IMU/odom cũ hoặc robot quay nhanh ⇒ hạ trọng số camera, không tăng."""
        if not self.imu_weighting_enabled:
            self.camera_scale = 1.0
            return 1.0
        now = time.monotonic()
        imu_age = now - self.latest_imu_time if self.latest_imu_time else None
        odom_age = now - self.latest_odom_time if self.latest_odom_time else None
        quality = motion_quality(
            self.latest_imu_gyro, 0.0, self.latest_odom_speed, imu_age,
            max_imu_age_s=self.max_imu_age_s,
            gyro_full_confidence_rad_s=self.gyro_full_confidence_rad_s,
            gyro_zero_confidence_rad_s=self.gyro_zero_confidence_rad_s,
            speed_full_confidence_mps=self.speed_full_confidence_mps,
            speed_zero_confidence_mps=self.speed_zero_confidence_mps,
        )
        if odom_age is None or odom_age > self.max_imu_age_s:
            quality = 0.0
        self.camera_scale = self.min_camera_scale + (1.0 - self.min_camera_scale) * float(quality)
        return self.camera_scale

    # ------------------------------------------------------------------- inputs
    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        if self.fusion is None:
            self.fusion = SlamVoxelFusion(
                msg.data, info.width, info.height, info.resolution,
                (info.origin.position.x, info.origin.position.y), self.params,
            )
        else:
            self.fusion.update_map(
                msg.data, info.width, info.height, info.resolution,
                (info.origin.position.x, info.origin.position.y),
            )
        self.map_msg = msg

    def on_scan(self, msg: LaserScan) -> None:
        if self.fusion is None:
            return
        T = self.matrix(self.frame(), msg.header.frame_id or "laser")
        if T is not None:
            self.fusion.add_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                                 msg.range_min, msg.range_max, T)

    def on_depth(self, msg: PointCloud2) -> None:
        if self.fusion is None:
            return
        T = self.matrix(self.frame(), msg.header.frame_id or "base_link")
        if T is None:
            return
        Tc = self.matrix(self.frame(), "camera_link")
        origin = Tc[:2, 3] if Tc is not None else T[:2, 3]
        self.fusion.add_cloud(cloud_xyz(msg), T, camera_xy=origin, scale=self._refresh_camera_scale())

    def on_scene(self, msg: String) -> None:
        if self.fusion is None:
            return
        try:
            scene = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        self.fusion.clear_person_mask()
        T = self.matrix(self.frame(), "base_link")
        if T is None:
            return
        people = []
        for obj in scene.get("objects", []) if isinstance(scene, dict) else []:
            if not isinstance(obj, dict) or obj.get("label") != "person" or not obj.get("certain", True):
                continue
            x, y = obj.get("x_m"), obj.get("y_m")
            if isinstance(x, (int, float)) and isinstance(y, (int, float)) and np.isfinite(x) and np.isfinite(y):
                people.append((float(x), float(y), 0.0, 1.0))
        if people:
            xy = (np.asarray(people) @ T.T)[:, :2]
            self.fusion.mask_person(xy)

    # ------------------------------------------------------------------ outputs
    def publish_cloud(self) -> None:
        """ADR-080: tâm voxel thật (z theo bin) → base_link, trong tầm cảm biến."""
        if not self.publish_confirmed_cloud:
            return
        stamp = self.get_clock().now().to_msg()
        points = self.fusion.cloud_points_map()
        if points.size:
            T_base_map = self.matrix("base_link", self.frame())
            if T_base_map is None:
                return
            homo = np.hstack((points, np.ones((points.shape[0], 1))))
            points = (T_base_map @ homo.T).T[:, :3]
            dist = np.linalg.norm(points[:, :2], axis=1)
            points = points[dist <= self.cloud_max_range_m]
        if points.shape[0] > self.max_cloud_points:
            idx = np.linspace(0, points.shape[0] - 1, self.max_cloud_points).astype(int)
            points = points[idx]
        self.cloud_pub.publish(make_cloud(points, "base_link", stamp))

    def publish(self) -> None:
        if self.fusion is None or self.map_msg is None:
            return
        self.publish_cloud()
        data = self.fusion.fused_data()
        signature = hash(data.tobytes())
        if signature == self.last_signature:
            return
        self.last_signature = signature
        grid = OccupancyGrid()
        grid.header.frame_id = self.frame()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info = self.map_msg.info
        grid.data = data.reshape(-1).tolist()
        self.grid_pub.publish(grid)
        self.publish_markers(self.fusion.projected_2d())

    def publish_markers(self, confirmed: np.ndarray) -> None:
        rr, cc = np.nonzero(confirmed)
        marker = Marker()
        marker.header.frame_id = self.frame()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id, marker.type = "slam_voxel", 0, Marker.CUBE_LIST
        marker.action = Marker.ADD if rr.size else Marker.DELETE
        marker.scale.x = marker.scale.y = float(self.fusion.res)
        marker.scale.z = 0.02
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.9, 0.1, 0.1, 0.9
        ox, oy, res = self.fusion.ox, self.fusion.oy, self.fusion.res
        marker.points = [Point(x=float(ox + (c + 0.5) * res), y=float(oy + (r + 0.5) * res), z=0.02)
                         for r, c in zip(rr, cc)]
        self.marker_pub.publish(MarkerArray(markers=[marker]))


def main(args=None):
    rclpy.init(args=args)
    node = SlamVoxelFusionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
