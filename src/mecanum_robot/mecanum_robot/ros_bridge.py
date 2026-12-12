import json
import math
import copy
from collections import deque
import threading
import time

import numpy as np

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from robot_localization.srv import SetPose
from PyQt5.QtCore import QObject, pyqtSignal
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan, Temperature
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String
from visualization_msgs.msg import Marker, MarkerArray
import rclpy
import tf2_ros

from .control_logic import (
    MANUAL_PWM_MIN,
    MANUAL_PWM_MAX,
    controller_telemetry_is_fresh,
    merge_gateway_status,
    synthesize_links_from_raw,
)
from .qos import COMMAND_QOS, ENCODER_QOS, SENSOR_QOS, STATE_QOS


class RosSignals(QObject):
    rviz_initial_pose = pyqtSignal(float, float, float)     # ADR-042: 2D Pose Estimate từ RViz (x, y, yaw) ⇒ nhớ vị trí ban đầu
    esp32 = pyqtSignal(dict)
    stm32 = pyqtSignal(dict)
    gateway = pyqtSignal(dict)
    pose = pyqtSignal(dict)
    imu = pyqtSignal(dict)
    gamepad = pyqtSignal(dict)
    navigation = pyqtSignal(dict)
    nav_goal_active = pyqtSignal(bool)
    nav2_ready = pyqtSignal(bool)
    rviz_costmap_visibility = pyqtSignal(bool)
    mit_enable_request = pyqtSignal(bool)
    global_costmap = pyqtSignal(object)
    global_plan = pyqtSignal(object)
    error = pyqtSignal(str)
    ai_reply = pyqtSignal(dict)       # ADR-030: trợ lý AI → khung chat
    ai_action = pyqtSignal(dict)      # ADR-030: AI nhờ dashboard (goto điểm đến, đồng bộ STOP)
    ai_voice_state = pyqtSignal(dict)       # giọng nói: đang nghe / nghe thấy / nhận dạng / đọc
    ai_voice_level = pyqtSignal(int, list)  # biểu đồ sóng: nguồn 0=bạn/1=AI, mức 0..1
    ai_map_reply = pyqtSignal(dict)         # tool chỉnh bản đồ: AI nhận xét map + thông số làm sạch (ADR-036)
    scene = pyqtSignal(dict)                # /scene: vật YOLO + khoảng cách (khung "AI đang thấy gì", ADR-037)
    scene_status = pyqtSignal(dict)         # /scene/status: thời gian tiền xử lý/YOLO, chất lượng ảnh
    ai_voice_transcript = pyqtSignal(dict)  # câu nhận dạng được từ micro
    ai_request = pyqtSignal(str)            # /ai/request (gõ hoặc giọng nói) — tab Kiểm thử ghi tỷ lệ lệnh đúng


class DashboardRosNode(Node):
    def __init__(self):
        # ADR-012 + đo 2026-11-21 (WSL Mirror): với Discovery Server +
        # ROS_SUPER_CLIENT, participant rclpy có parameter services (mặc định)
        # KHÔNG khớp publisher Pi — đo 0 mẫu/6 s, trong khi cùng node tạo với
        # start_parameter_services=False nhận 31 mẫu/6 s và `ros2 topic echo`
        # (vốn tắt service) nhận đủ 5 Hz. Dashboard không dùng `ros2 param`
        # nên tắt service là an toàn, không đụng ROS graph hay safety.
        super().__init__("mecanum_dashboard", start_parameter_services=False)
        # Để Discovery Server đăng ký participant này TRƯỚC khi tạo ~30
        # subscription: nếu tạo ngay, nhiều endpoint bị bỏ sót (đo 0 mẫu với
        # 3 subscription khi không pre-spin, 50/179/96 mẫu khi có).
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        # ADR-090: lifecycle CLI (`ros2 lifecycle`) là participant ngắn hạn,
        # qua Discovery Server thường không thấy /get_state, /change_state đúng lúc
        # (log 2026-11-28 20:24: Node not found dù `ros2 node list` thấy node).
        # Dashboard đã có participant sống suốt app ⇒ tạo sẵn client ở đây để
        # fallback transition trực tiếp, không phụ thuộc CLI/daemon.
        self._lifecycle_lock = threading.Lock()
        self._lifecycle_clients: dict[str, tuple] = {}
        for name in (
            "map_server", "amcl", "controller_server", "smoother_server",
            "planner_server", "behavior_server", "bt_navigator",
            "waypoint_follower", "velocity_smoother", "collision_monitor",
        ):
            self._lifecycle_clients[name] = (
                self.create_client(GetState, f"/{name}/get_state"),
                self.create_client(ChangeState, f"/{name}/change_state"),
            )
        self.signals = RosSignals()
        self.command_pub = self.create_publisher(String, "/robot/command", COMMAND_QOS)
        # Keep operator teleop separate from Nav2's velocity-smoother output.
        # Multiple publishers on /cmd_vel have no arbitration and can overwrite
        # autonomous commands nondeterministically.
        # Keep dashboard button/keyboard commands separate from the physical
        # gamepad stream.  The controller arbitrates these two manual sources
        # so a late zero or repeated button command cannot jerk the robot.
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_dashboard", COMMAND_QOS)
        self.nav_speed_pub = self.create_publisher(
            Float32, "/robot/nav_speed_scale", COMMAND_QOS
        )
        self.nav_pwm_limit_pub = self.create_publisher(
            Int32, "/robot/nav_pwm_limit", COMMAND_QOS
        )
        self.manual_pwm_limit_pub = self.create_publisher(
            Int32, "/robot/manual_pwm_limit", COMMAND_QOS
        )
        self.nav_speed_limits_pub = self.create_publisher(
            Float32MultiArray, "/robot/nav_speed_limits", COMMAND_QOS
        )
        self.reset_pub = self.create_publisher(String, "/robot/reset_pose", COMMAND_QOS)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", COMMAND_QOS
        )
        self.latest_initial_pose_request = None
        self.latest_initial_pose_request_time = 0.0
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/initialpose",
            self.on_initial_pose_request,
            COMMAND_QOS,
        )
        self.gamepad_pub = self.create_publisher(String, "/robot/gamepad/command", COMMAND_QOS)
        rviz_mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.route_status_pub = self.create_publisher(String, "/robot/nav2/route_status", COMMAND_QOS)
        # Publish the dashboard's selected owner for Pi-side clients such as
        # the MIT HTTP bridge. Transient-local lets a newly restarted bridge
        # immediately learn the current mode; laptop_controller is still the
        # final arbiter for every motor command.
        self.control_mode_pub = self.create_publisher(
            String, "/robot/control_mode", rviz_mode_qos
        )
        self.mit_enabled_pub = self.create_publisher(
            Bool, "/robot/mit/enabled", rviz_mode_qos
        )
        self.create_subscription(
            Bool, "/robot/mit/request", self.on_mit_enable_request, COMMAND_QOS
        )
        # ADR-084: latch trạng thái opt-in để controller khởi động sau vẫn biết.
        self.slam_teleop_smoothing_pub = self.create_publisher(
            Bool, "/robot/slam_teleop_smoothing", rviz_mode_qos
        )
        self.rviz_mode_pub = self.create_publisher(String, "/robot/rviz_frame_mode", rviz_mode_qos)
        # ADR-030: trợ lý AI local (node mecanum_ai/ai_assistant). Bật/tắt latched để node khởi động sau vẫn biết.
        self.ai_enabled_pub = self.create_publisher(Bool, "/ai/enabled", rviz_mode_qos)
        self.ai_request_pub = self.create_publisher(String, "/ai/request", STATE_QOS)
        self.create_subscription(String, "/ai/reply", self._on_ai_json(self.signals.ai_reply), STATE_QOS)
        self.create_subscription(String, "/ai/action", self._on_ai_json(self.signals.ai_action), STATE_QOS)
        self.ai_voice_pub = self.create_publisher(Bool, "/ai/voice/enable", rviz_mode_qos)
        self.ai_context_pub = self.create_publisher(String, "/ai/context", rviz_mode_qos)
        self.ai_map_request_pub = self.create_publisher(String, "/ai/map/request", 10)
        self.create_subscription(String, "/scene", self._on_ai_json(self.signals.scene), 1)
        self.create_subscription(String, "/scene/status", self._on_ai_json(self.signals.scene_status),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String, "/ai/map/reply", self._on_ai_json(self.signals.ai_map_reply), 10)
        self.ai_tts_pub = self.create_publisher(Bool, "/ai/voice/tts", rviz_mode_qos)
        self.create_subscription(String, "/ai/voice/state", self._on_ai_json(self.signals.ai_voice_state), STATE_QOS)
        self.create_subscription(Float32MultiArray, "/ai/voice/level", self._on_ai_voice_level, 10)
        self.create_subscription(String, "/ai/voice/transcript", self._on_ai_json(self.signals.ai_voice_transcript),
                                 STATE_QOS)
        self.rviz_costmap_pub = self.create_publisher(String, "/robot/rviz_costmap_visibility", rviz_mode_qos)
        self.create_subscription(
            String,
            "/robot/rviz_costmap_visibility/status",
            self.on_rviz_costmap_visibility,
            rviz_mode_qos,
        )
        self.route_graph_pub = self.create_publisher(MarkerArray, "/nav2_route_graph/markers", rviz_mode_qos)
        self.set_rviz_frame_mode("odom")
        self.set_control_mode("STOP")
        self.set_mit_enabled(False)
        self.last_ui_emit = {}
        # Fusion reads a single immutable scan snapshot. The ROS callback only
        # copies scalar metadata/ranges; projection is done off the executor.
        self._fusion_scan_lock = threading.Lock()
        self._fusion_scan_snapshots = deque(maxlen=5)
        self.last_imu_received = 0.0
        self.imu_rate_hz = 0.0
        self.imu_temperature_c = None
        # ESP32/STM32 telemetry can arrive from machine 1's robot_controller
        # (enriched with calibration + AUTO state) or straight from the Pi
        # gateway (raw firmware frames).  Machine 2 shares the robot hotspot
        # with the Pi but not always with machine 1, so the raw topics act as
        # a fallback while the controller stream is quiet.
        self.controller_esp32_time = 0.0
        self.controller_stm32_time = 0.0
        self.controller_status = {}
        self.controller_status_time = 0.0
        self.pi_hardware = {}
        self.pi_hardware_time = 0.0
        # Arrival time of raw frames straight from the Pi bridge.  Used both as
        # a telemetry fallback and to keep ESP32/STM32 ONLINE even when
        # /robot/hardware/status is momentarily missing.
        self.raw_esp32_time = 0.0
        self.raw_stm32_time = 0.0
        # 2026-11-19: các subscription trạng thái ESP32/STM32 được giữ trong danh sách để TẠO LẠI khi im lặng quá lâu
        # (Discovery Server khởi động lại lúc tunnel rớt ⇒ dashboard có thể không khớp lại, đèn OFFLINE mãi).
        self.status_subscriptions = []
        self.status_resubscribe_count = 0
        self.last_status_resubscribe = time.monotonic()
        self.status_node_started = time.monotonic()
        self._create_status_subscriptions()
        self.create_timer(1.0, self.check_status_streams)
        self.create_subscription(String, "/robot/gamepad/status", self.on_gamepad, SENSOR_QOS)
        self.create_subscription(Odometry, "/odom", self.on_odom, SENSOR_QOS)
        self.create_subscription(LaserScan, "/scan/local", self.on_fusion_scan, SENSOR_QOS)
        # Stream map-frame Nav2 data to the dashboard's normalized map canvas.
        # Keep the GUI as a view only: planning and obstacle marking still use
        # the original OccupancyGrid topics owned by Nav2.
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.on_global_costmap, STATE_QOS
        )
        self.create_subscription(Path, "/plan", self.on_global_plan, STATE_QOS)
        # AMCL publishes its estimated base pose directly in `map`. Use this
        # as the localization readiness signal instead of depending only on a
        # same-cycle TF lookup (which can briefly miss during AMCL startup).
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl_pose, SENSOR_QOS
        )
        # ADR-031: RViz "2D Goal Pose" phát /robot/rviz_goal_pose (rviz/*.rviz). Trước đây là /goal_pose — nhưng
        # bt_navigator Humble tự nghe /goal_pose, cộng với cầu này ⇒ Nav2 nhận 2 goal mỗi lần bấm. Giờ chỉ một chủ gửi goal.
        self.create_subscription(PoseStamped, "/robot/rviz_goal_pose", self.on_goal_pose, SENSOR_QOS)
        # RViz's Nav2 Goal tool talks directly to bt_navigator, bypassing this
        # dashboard's action client. Observe both action status topics so the
        # dashboard can lock out joystick control for externally sent goals.
        self._nav_action_active = {
            "navigate_to_pose": False,
            "navigate_through_poses": False,
        }
        self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            lambda msg: self.on_nav_action_status("navigate_to_pose", msg),
            COMMAND_QOS,
        )
        self.create_subscription(
            GoalStatusArray,
            "/navigate_through_poses/_action/status",
            lambda msg: self.on_nav_action_status("navigate_through_poses", msg),
            COMMAND_QOS,
        )
        # The filtered IMU is produced locally by imu_filter_madgwick (same
        # laptop, same data the EKF uses).  Reading it instead of the raw Pi
        # topic keeps the IMU panel stable when the tunnel has a short hiccup;
        # /imu/data_raw is still published by the Pi for diagnostics.
        self.create_subscription(Imu, "/imu/data", self.on_imu, SENSOR_QOS)
        # Tab "Kiểm thử & Báo cáo" (phiếu giao đề tài mục 5): đo độ trễ dữ liệu khi tới laptop — chỉ ghi khi đang đo.
        self.latency_probe = None
        self.latest_odom_raw_pose = None
        self.create_subscription(LaserScan, "/scan", lambda m: self._probe_age("LiDAR /scan", m.header.stamp), SENSOR_QOS)
        self.create_subscription(Imu, "/imu/data_raw", lambda m: self._probe_age("IMU /imu/data_raw", m.header.stamp),
                                 SENSOR_QOS)
        self.create_subscription(Odometry, "/odom_raw", self._on_odom_raw, SENSOR_QOS)
        self.create_subscription(String, "/ai/request", lambda m: self.signals.ai_request.emit(str(m.data)), 10)
        self.create_subscription(Temperature, "/imu/temperature", self.on_imu_temperature, SENSOR_QOS)

        # Nav2 NavigateToPose action client so the dashboard can send goals and
        # cancel them without depending on the RViz panel.
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.route_client = ActionClient(
            self, NavigateThroughPoses, "navigate_through_poses"
        )
        self.nav_goal_handle = None
        self._goal_generation = 0
        self._route_id = ""
        self._route_labels = []
        self._route_points = []
        self._route_last_remaining = 0
        self._route_is_sequence = False
        self._route_complete_on_success = True
        self._last_nav2_ready = None

        # robot_localization SetPose service: snaps the EKF fused pose to a
        # given (x, y, yaw) in the odom frame.  Without this the filter keeps
        # whatever pose it integrated before a reset, so RViz (Fixed Frame =
        # odom) still shows the robot far from the grid origin after the user
        # repositions the chassis.  start_slam() and reset_pose_origin() both
        # call reset_ekf_pose() so the map always anchors at the odom origin.
        self.ekf_set_pose_client = self.create_client(SetPose, "/ekf_filter_node/set_pose")
        # Ground panel iconography follows the MAP frame, not raw odom.
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.last_odom_twist = (0.0, 0.0, 0.0)
        # Latest raw odometry pose for motion-test drift comparison.  This is
        # updated independently of the GUI throttle so a result callback sees
        # a sample close to the goal completion time.
        self.latest_odom_pose = None
        self.create_timer(0.15, self.emit_map_pose)
        self.create_timer(0.5, self.emit_nav2_ready)
        self.create_timer(0.25, self.emit_gateway)

    @staticmethod
    def _wait_lifecycle_future(future, timeout: float):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not future.done():
            time.sleep(0.02)  # rclpy.spin() ở thread app đang xử lý response
        if not future.done():
            return None
        try:
            return future.result()
        except Exception:
            return None

    def lifecycle_state_id(self, name: str, timeout: float = 4.0) -> int:
        """ADR-090: đọc state lifecycle qua client có sẵn của dashboard."""
        pair = self._lifecycle_clients.get(name)
        if not pair:
            return 0
        client = pair[0]
        with self._lifecycle_lock:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not client.service_is_ready():
                time.sleep(0.02)
            if not client.service_is_ready():
                return 0
            response = self._wait_lifecycle_future(
                client.call_async(GetState.Request()), timeout
            )
        return int(response.current_state.id) if response else 0

    def lifecycle_transition(self, name: str, transition_id: int,
                             timeout: float = 10.0) -> bool:
        """ADR-090: gửi configure/activate trực tiếp, không qua `ros2 lifecycle` CLI."""
        pair = self._lifecycle_clients.get(name)
        if not pair:
            return False
        client = pair[1]
        with self._lifecycle_lock:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not client.service_is_ready():
                time.sleep(0.02)
            if not client.service_is_ready():
                return False
            request = ChangeState.Request(
                transition=Transition(transition=int(transition_id))
            )
            response = self._wait_lifecycle_future(client.call_async(request), timeout)
        return bool(response and response.success)

    def on_fusion_scan(self, msg: LaserScan) -> None:
        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        snapshot = {
            "frame_id": str(msg.header.frame_id),
            "stamp_s": stamp_s,
            "angle_min": float(msg.angle_min),
            "angle_increment": float(msg.angle_increment),
            "time_increment": float(msg.time_increment),
            "scan_time": float(msg.scan_time),
            "range_min": float(msg.range_min),
            "range_max": float(msg.range_max),
            "ranges": tuple(float(value) for value in msg.ranges),
            "received_monotonic": time.monotonic(),
        }
        with self._fusion_scan_lock:
            self._fusion_scan_snapshots.append(snapshot)

    def latest_fusion_scan(self):
        with self._fusion_scan_lock:
            return tuple(self._fusion_scan_snapshots)

    def fusion_transform_matrix(self) -> np.ndarray:
        """Return latest TF target camera optical frame, source laser."""
        return self._lookup_matrix("camera_optical_frame", "laser")

    def laser_in_base_matrix(self) -> np.ndarray:
        """Return the static URDF transform base_link <- laser (always published).

        The camera overlay composes this with the calibrated camera pose from
        the extrinsic YAML, so it neither needs the optional ``camera_tf``
        frames nor an app restart after re-calibration (ADR-013).
        """
        return self._lookup_matrix("base_link", "laser")

    def _lookup_matrix(self, target: str, source: str) -> np.ndarray:
        transform = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time()).transform
        t, q = transform.translation, transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        matrix = np.eye(4, dtype=np.float64)
        matrix[:3, :3] = [
            [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
            [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
        ]
        matrix[:3, 3] = [t.x, t.y, t.z]
        return matrix

    def on_nav_action_status(self, action_name: str, message: GoalStatusArray) -> None:
        active_states = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        self._nav_action_active[action_name] = any(
            item.status in active_states for item in message.status_list
        )
        self.signals.nav_goal_active.emit(any(self._nav_action_active.values()))

    @staticmethod
    def _grid_snapshot(message: OccupancyGrid) -> dict:
        origin = message.info.origin
        q = origin.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return {
            "frame_id": message.header.frame_id.lstrip("/"),
            "width": int(message.info.width),
            "height": int(message.info.height),
            "resolution": float(message.info.resolution),
            "origin": (float(origin.position.x), float(origin.position.y), yaw),
            "data": tuple(int(value) for value in message.data),
        }

    def on_global_costmap(self, message: OccupancyGrid) -> None:
        if message.header.frame_id.lstrip("/") != "map":
            return
        if not self.ui_due("global_costmap_canvas", 0.4):
            return
        self.signals.global_costmap.emit(self._grid_snapshot(message))

    def on_global_plan(self, message: Path) -> None:
        if message.header.frame_id.lstrip("/") != "map":
            return
        if not self.ui_due("global_plan_canvas", 0.3):
            return
        self.signals.global_plan.emit([
            (float(item.pose.position.x), float(item.pose.position.y))
            for item in message.poses
        ])

    def publish_route_graph(self, nodes, edges) -> None:
        """Publish the saved map-frame route graph for every connected RViz."""
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        clear = Marker()
        clear.header.frame_id = "map"
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        node_by_id = {int(node_id): (float(x), float(y)) for node_id, x, y in nodes}
        route = Marker()
        route.header.frame_id = "map"
        route.header.stamp = stamp
        route.ns = "saved_route_edges"
        route.id = 0
        route.type = Marker.LINE_LIST
        route.action = Marker.ADD
        route.pose.orientation.w = 1.0
        route.scale.x = 0.045
        route.color.r, route.color.g, route.color.b, route.color.a = 1.0, 0.36, 0.05, 1.0
        for start, end in edges:
            if int(start) not in node_by_id or int(end) not in node_by_id:
                continue
            for x, y in (node_by_id[int(start)], node_by_id[int(end)]):
                point = type(route.pose.position)()
                point.x, point.y, point.z = x, y, 0.05
                route.points.append(point)
        markers.markers.append(route)
        dots = Marker()
        dots.header.frame_id = "map"
        dots.header.stamp = stamp
        dots.ns = "saved_route_nodes"
        dots.id = 0
        dots.type = Marker.SPHERE_LIST
        dots.action = Marker.ADD
        dots.pose.orientation.w = 1.0
        dots.scale.x = dots.scale.y = dots.scale.z = 0.11
        dots.color.r, dots.color.g, dots.color.b, dots.color.a = 0.05, 0.72, 1.0, 1.0
        for _node_id, x, y in nodes:
            point = type(route.pose.position)()
            point.x, point.y, point.z = float(x), float(y), 0.07
            dots.points.append(point)
        markers.markers.append(dots)
        self.route_graph_pub.publish(markers)

    def emit_nav2_ready(self) -> None:
        """Expose action-server readiness; Nav2 activates this server at lifecycle bringup."""
        ready = self.nav_client.server_is_ready()
        if ready != self._last_nav2_ready:
            self._last_nav2_ready = ready
            self.signals.nav2_ready.emit(ready)

    STATUS_SILENT_S = 8.0          # không có bản tin trạng thái nào trong chừng này giây ⇒ coi như mất khớp DDS
    STATUS_RESUBSCRIBE_COOLDOWN_S = 15.0

    def _create_status_subscriptions(self) -> None:
        specs = (
            ("/robot/esp32/telemetry", self.on_esp32, SENSOR_QOS),
            ("/robot/stm32/telemetry", self.on_stm32, SENSOR_QOS),
            ("/robot/gateway/status", self.on_gateway, SENSOR_QOS),
            # Direct Pi gateway: raw ESP32/STM32 frames + raw serial link status.
            ("/robot/bridge/esp32/rx", self.on_esp32_raw, ENCODER_QOS),
            # Best-effort readers interoperate with deployed older Pi images as
            # well as the newer reliable publishers.
            ("/robot/bridge/stm32/rx", self.on_stm32_raw, SENSOR_QOS),
            ("/robot/hardware/status", self.on_hardware_status, SENSOR_QOS),
        )
        self.status_subscriptions = [self.create_subscription(String, topic, cb, qos) for topic, cb, qos in specs]

    def last_status_time(self) -> float:
        return max(self.controller_esp32_time, self.controller_stm32_time, self.controller_status_time,
                   self.pi_hardware_time, self.raw_esp32_time, self.raw_stm32_time)

    def status_resubscribe_due(self, now: float) -> bool:
        """True khi mọi nguồn trạng thái ESP32/STM32 im lặng > STATUS_SILENT_S (kể cả chưa từng có) và đã qua cooldown."""
        reference = self.last_status_time() or self.status_node_started
        return (now - reference > self.STATUS_SILENT_S
                and now - self.last_status_resubscribe > self.STATUS_RESUBSCRIBE_COOLDOWN_S)

    def check_status_streams(self) -> None:
        """Tự hồi: huỷ + tạo lại subscription trạng thái ⇒ endpoint mới được quảng bá lại lên Discovery Server."""
        now = time.monotonic()
        if not self.status_resubscribe_due(now):
            return
        self.last_status_resubscribe = now
        self.status_resubscribe_count += 1
        for sub in self.status_subscriptions:
            try:
                self.destroy_subscription(sub)
            except Exception:  # noqa: BLE001 — đã bị huỷ
                pass
        self._create_status_subscriptions()
        self.get_logger().warn(
            f"dashboard: {self.STATUS_SILENT_S:.0f} s không nhận trạng thái ESP32/STM32 — tạo lại subscription trạng thái "
            f"(lần {self.status_resubscribe_count}; thường do Discovery Server vừa khởi động lại khi tunnel rớt)")

    def ui_due(self, stream: str, period_s: float) -> bool:
        """Throttle only GUI work; ROS control and safety rates are untouched."""
        now = time.monotonic()
        if now - self.last_ui_emit.get(stream, 0.0) < period_s:
            return False
        self.last_ui_emit[stream] = now
        return True

    def set_rviz_frame_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        self.rviz_mode_pub.publish(msg)

    def set_rviz_costmap_visibility(self, visible: bool) -> None:
        msg = String()
        msg.data = "show" if visible else "hide"
        self.rviz_costmap_pub.publish(msg)

    def on_rviz_costmap_visibility(self, msg: String) -> None:
        state = msg.data.strip().lower()
        if state in ("show", "hide"):
            self.signals.rviz_costmap_visibility.emit(state == "show")

    def decode(self, message: String, signal) -> None:
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                raise ValueError("telemetry không phải object")
            signal.emit(data)
        except (json.JSONDecodeError, ValueError) as exc:
            self.signals.error.emit(str(exc))

    def on_esp32(self, message: String) -> None:
        """Enriched ESP32 telemetry published by machine 1's robot_controller."""
        self.controller_esp32_time = time.monotonic()
        if self.ui_due("esp32", 0.10):
            self.decode(message, self.signals.esp32)

    def on_stm32(self, message: String) -> None:
        """Enriched STM32 telemetry published by machine 1's robot_controller."""
        self.controller_stm32_time = time.monotonic()
        if self.ui_due("stm32", 0.10):
            self.decode(message, self.signals.stm32)

    def on_esp32_raw(self, message: String) -> None:
        """Pi ``/robot/bridge/esp32/rx`` - used only while machine 1 is quiet."""
        self.raw_esp32_time = time.monotonic()
        if controller_telemetry_is_fresh(self.controller_esp32_time, self.raw_esp32_time):
            return
        if self.ui_due("esp32", 0.10):
            self.decode(message, self.signals.esp32)

    def on_stm32_raw(self, message: String) -> None:
        """Pi ``/robot/bridge/stm32/rx`` - used only while machine 1 is quiet."""
        self.raw_stm32_time = time.monotonic()
        if controller_telemetry_is_fresh(self.controller_stm32_time, self.raw_stm32_time):
            return
        if self.ui_due("stm32", 0.10):
            self.decode(message, self.signals.stm32)

    def on_hardware_status(self, message: String) -> None:
        """Pi ``/robot/hardware/status`` - raw serial link state of the gateway."""
        try:
            data = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        self.pi_hardware = data
        self.pi_hardware_time = time.monotonic()
        self.emit_gateway()

    def on_gateway(self, message: String) -> None:
        """Enriched status published by machine 1's robot_controller."""
        try:
            data = json.loads(message.data)
        except json.JSONDecodeError:
            self.signals.error.emit("gateway: JSON không hợp lệ")
            return
        if not isinstance(data, dict):
            return
        self.controller_status = data
        self.controller_status_time = time.monotonic()
        self.emit_gateway()

    def emit_gateway(self) -> None:
        """Publish a merged status view for the connection indicators.

        Thứ tự ưu tiên cho trường trạng thái serial (ESP32/STM32):

        1. Raw frame thấy được trên chính máy này (``/robot/bridge/*/rx``) -
           đo tại thời điểm frame thật sự tới nơi, nên không thể bị cũ.
        2. Payload của ``robot_controller`` - cũng đo trên máy này.
        3. Payload của Pi - đo bên kia đường tunnel, nên có thể cũ vài giây khi
           đường truyền bị nghẹn.

        Nhờ vậy đèn ONLINE/OFFLINE phản ánh đúng việc board có đang gửi
        telemetry hay không, thay vì phản ánh độ trễ của đường truyền.
        """
        now = time.monotonic()
        merged = merge_gateway_status(
            self.pi_hardware,
            self.pi_hardware_time,
            self.controller_status,
            self.controller_status_time,
            now,
        )
        # Raw frames prove the serial links even if /robot/hardware/status is
        # momentarily missing, and they are measured locally, so they win.
        synthesize_links_from_raw(
            merged,
            {"esp32": self.raw_esp32_time, "stm32": self.raw_stm32_time},
            now,
        )
        # Whether machine 1's robot core (controller/EKF/SLAM/Nav2) is reachable
        # decides if the dashboard's commands can actually reach the robot.
        merged["controller_alive"] = controller_telemetry_is_fresh(
            max(self.controller_esp32_time, self.controller_stm32_time), now
        )
        if not self.ui_due("gateway", 0.20):
            return
        # Always emit (even when every source is stale) so the dashboard can
        # flip the indicators back to OFFLINE instead of freezing on the last
        # good frame.
        self.signals.gateway.emit(merged)

    def emit_map_pose(self) -> None:
        """Publish robot pose and its frame; map overlays require AMCL/SLAM TF."""
        frame_id = "map"
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "base_footprint", rclpy.time.Time()
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            frame_id = "odom"
            try:
                transform = self.tf_buffer.lookup_transform(
                    "odom", "base_footprint", rclpy.time.Time()
                )
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                return
        if frame_id != "map":
            # A temporary missing map->odom must not overwrite a valid AMCL
            # pose already delivered on /amcl_pose.
            return
        t = transform.transform.translation
        q = transform.transform.rotation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        vx, vy, wz = self.last_odom_twist
        if not self.ui_due("map_pose", 0.12):
            return
        self.signals.pose.emit({
            "x": t.x, "y": t.y, "theta": theta, "vx": vx, "vy": vy, "wz": wz,
            "frame_id": frame_id,
        })

    def on_amcl_pose(self, message: PoseWithCovarianceStamped) -> None:
        """Forward a valid AMCL estimate even if map->odom TF is catching up."""
        if message.header.frame_id.lstrip("/") != "map":
            return
        pose = message.pose.pose
        q = pose.orientation
        theta = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if not self.ui_due("map_pose", 0.12):
            return
        vx, vy, wz = self.last_odom_twist
        self.signals.pose.emit({
            "x": pose.position.x, "y": pose.position.y, "theta": theta,
            "vx": vx, "vy": vy, "wz": wz, "frame_id": "map",
        })

    def on_odom(self, message: Odometry) -> None:
        pose = message.pose.pose
        q = pose.orientation
        # base_link +X is the physical nose, matching the MPU6050 X axis.
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.latest_odom_pose = (
            float(pose.position.x), float(pose.position.y), float(theta)
        )
        if not self.ui_due("odom", 0.10):
            return
        self.last_odom_twist = (
            message.twist.twist.linear.x,
            message.twist.twist.linear.y,
            message.twist.twist.angular.z,
        )
        # Không phát directly ground plot bằng góc/toạ độ odom thật trục nữa, mà
        # chỉ lấy tốc độ. Tọa độ hiển thị phụ thuộc vào map-frame TF và được cập
        # nhật chuyên qua emit_map_pose.

    def _probe_age(self, name: str, stamp) -> None:
        probe = self.latency_probe
        if probe is None:
            return
        sent = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if sent <= 0.0:
            return
        probe.add(name, self.get_clock().now().nanoseconds * 1e-9 - sent)

    def _on_odom_raw(self, message: Odometry) -> None:
        pose = message.pose.pose
        q = pose.orientation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.latest_odom_raw_pose = (float(pose.position.x), float(pose.position.y), float(theta))

    def on_imu_temperature(self, message: Temperature) -> None:
        if math.isfinite(message.temperature):
            self.imu_temperature_c = float(message.temperature)

    def on_imu(self, message: Imu) -> None:
        now = time.monotonic()
        if self.last_imu_received > 0.0:
            delta = now - self.last_imu_received
            if 0.001 < delta < 1.0:
                instant_rate = 1.0 / delta
                self.imu_rate_hz = instant_rate if self.imu_rate_hz <= 0.0 else 0.90 * self.imu_rate_hz + 0.10 * instant_rate
        self.last_imu_received = now
        orientation = message.orientation
        quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
        quaternion_norm = math.sqrt(sum(value * value for value in quaternion))
        if (
            message.orientation_covariance[0] >= 0.0
            and all(math.isfinite(value) for value in quaternion)
            and quaternion_norm > 1.0e-6
        ):
            x, y, z, w = (value / quaternion_norm for value in quaternion)
        if not self.ui_due("imu", 0.10):
            return
        acceleration = message.linear_acceleration
        angular = message.angular_velocity
        values = (acceleration.x, acceleration.y, acceleration.z, angular.x, angular.y, angular.z)
        if not all(math.isfinite(value) for value in values):
            return
        # The accelerometer measures gravity as well as chassis acceleration.
        # Remove the gravity vector using Madgwick's attitude for the dashboard
        # only; /imu/data itself stays untouched for the controller and EKF.
        if (
            message.orientation_covariance[0] >= 0.0
            and all(math.isfinite(value) for value in quaternion)
            and quaternion_norm > 1.0e-6
        ):
            x, y, z, w = (value / quaternion_norm for value in quaternion)
            gravity_sensor = (
                2.0 * (x * z - w * y) * 9.80665,
                2.0 * (y * z + w * x) * 9.80665,
                (1.0 - 2.0 * (x * x + y * y)) * 9.80665,
            )
            dynamic_accel = [
                value - gravity
                for value, gravity in zip(
                    (acceleration.x, acceleration.y, acceleration.z), gravity_sensor
                )
            ]
            roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
            sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
            pitch = math.asin(sin_pitch)
        else:
            # Before the attitude filter has initialized, keep the old
            # accelerometer-derived tilt and raw acceleration as a fallback.
            dynamic_accel = [acceleration.x, acceleration.y, acceleration.z]
            roll = math.atan2(acceleration.y, acceleration.z)
            pitch = math.atan2(-acceleration.x, math.hypot(acceleration.y, acceleration.z))
        # Ignore sub-noise residuals so a stationary robot does not show a
        # slowly wandering acceleration arrow due to MPU6050 quantization.
        dynamic_accel = [0.0 if abs(value) < 0.06 else value for value in dynamic_accel]
        self.signals.imu.emit({
            "ax": dynamic_accel[0], "ay": dynamic_accel[1], "az": dynamic_accel[2],
            "gx": angular.x, "gy": angular.y, "gz": angular.z,
            "roll_deg": math.degrees(roll), "pitch_deg": math.degrees(pitch),
            "temperature_c": self.imu_temperature_c,
            "rate_hz": self.imu_rate_hz,
        })

    def send_command(self, target: str, command: str) -> None:
        message = String()
        message.data = json.dumps({"target": target, "command": command}, separators=(",", ":"))
        self.command_pub.publish(message)

    def set_control_mode(self, mode: str) -> None:
        """Mirror the dashboard mode to remote input bridges over DDS."""
        value = str(mode).strip().upper()
        if value not in ("STOP", "MANUAL", "MIT", "AUTO", "NAV", "NL"):
            value = "STOP"
        self.control_mode_pub.publish(String(data=value))

    def publish_route_status(self, status: str, **fields) -> None:
        payload = {"status": str(status).upper(), "time": time.time(), **fields}
        self.route_status_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def set_mit_enabled(self, enabled: bool) -> None:
        self.mit_enabled_pub.publish(Bool(data=bool(enabled)))

    def set_slam_teleop_smoothing(self, enabled: bool) -> None:
        """ADR-084: publish latched opt-in state for laptop_controller."""
        self.slam_teleop_smoothing_pub.publish(Bool(data=bool(enabled)))

    def _on_ai_voice_level(self, msg) -> None:
        data = list(msg.data)
        if len(data) >= 2:
            self.signals.ai_voice_level.emit(int(data[0]), [float(v) for v in data[1:]])

    @staticmethod
    def _on_ai_json(signal):
        def callback(msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            if isinstance(data, dict):
                signal.emit(data)
        return callback

    def send_ai_map_request(self, payload: dict) -> None:
        self.ai_map_request_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def set_ai_enabled(self, enabled: bool) -> None:
        self.ai_enabled_pub.publish(Bool(data=bool(enabled)))

    def publish_ai_context(self, context: dict) -> None:
        self.ai_context_pub.publish(String(data=json.dumps(context, ensure_ascii=False)))

    def set_ai_voice(self, mic_on: bool, tts_on: bool) -> None:
        self.ai_voice_pub.publish(Bool(data=bool(mic_on)))
        self.ai_tts_pub.publish(Bool(data=bool(tts_on)))

    def send_ai_request(self, text: str) -> None:
        self.ai_request_pub.publish(String(data=str(text)))

    def on_mit_enable_request(self, msg: Bool) -> None:
        self.signals.mit_enable_request.emit(bool(msg.data))

    def send_twist(self, vx: float, vy: float, wz: float) -> None:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_vel_pub.publish(message)

    def set_nav_speed_scale(self, percent: int) -> None:
        """Scale Nav2 commands at the robot controller (30–100%)."""
        value = max(30, min(100, int(percent))) / 100.0
        self.nav_speed_pub.publish(Float32(data=value))

    def set_nav_pwm_limit(self, pwm: int) -> None:
        """Set the STM32 final PWM ceiling used only by Nav2 wheel commands."""
        self.nav_pwm_limit_pub.publish(Int32(data=max(MANUAL_PWM_MIN, min(MANUAL_PWM_MAX, int(pwm)))))  # ADR-039

    def set_manual_pwm_limit(self, pwm: int) -> None:
        """Set the final PWM ceiling for MANUAL joystick/dashboard commands."""
        self._manual_pwm_requested = int(pwm)
        cap = getattr(self, "_mapping_pwm_cap", None)
        value = int(pwm) if cap is None else min(int(pwm), int(cap))
        self.manual_pwm_limit_pub.publish(Int32(data=max(MANUAL_PWM_MIN, min(MANUAL_PWM_MAX, value))))

    def set_mapping_speed_cap(self, cap) -> None:
        """ADR-050: khi SLAM vẽ map, giới hạn tốc độ lái tay (PWM 130 ≈ 39 rpm ≈ 0.16 m/s, quay ≈ 0.7 rad/s) — scan trễ tới 0.3 s
        qua Wi-Fi + xe chạy/quay nhanh ⇒ scan khớp sai ⇒ map nhòe/chồng. None ⇒ trả lại thanh PWM của người dùng."""
        self._mapping_pwm_cap = None if cap is None else int(cap)
        self.set_manual_pwm_limit(getattr(self, "_manual_pwm_requested", MANUAL_PWM_MAX))

    def set_nav_speed_limits(self, diagonal_mps: float, lateral_mps: float,
                             rotation_radps: float) -> None:
        """Set Nav2's final XY, lateral, and spin-in-place speed caps."""
        message = Float32MultiArray()
        message.data = [float(diagonal_mps), float(lateral_mps), float(rotation_radps)]
        self.nav_speed_limits_pub.publish(message)

    def on_gamepad(self, message: String) -> None:
        if not self.ui_due("gamepad", 0.10):
            return
        self.decode(message, self.signals.gamepad)

    def send_gamepad(self, enabled: bool, **settings) -> None:
        payload = {"enabled": bool(enabled)}
        payload.update({key: float(value) for key, value in settings.items()})
        self.gamepad_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def send_initial_pose(self, x: float, y: float, theta: float, frame_id: str = "map") -> None:
        """Publish an AMCL initial pose (used by RViz's 2D Pose Estimate too)."""
        message = PoseWithCovarianceStamped()
        # AMCL transforms this pose through odom at the supplied stamp. A
        # laptop-now stamp can be newer than the latest EKF odometry by one
        # control cycle, making AMCL report future extrapolation and delaying
        # map->odom (so RViz cannot place the robot in its map frame). Zero
        # means "use the latest available TF" in AMCL.
        message.header.stamp.sec = 0
        message.header.stamp.nanosec = 0
        message.header.frame_id = frame_id
        message.pose.pose.position.x = float(x)
        message.pose.pose.position.y = float(y)
        message.pose.pose.orientation.z = math.sin(float(theta) / 2.0)
        message.pose.pose.orientation.w = math.cos(float(theta) / 2.0)
        # Standard AMCL initial-pose covariance: 0.25 m^2 xy, 0.0685 rad^2 yaw.
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.06853891945200942
        self.initial_pose_pub.publish(message)

    def on_initial_pose_request(self, message: PoseWithCovarianceStamped) -> None:
        """Remember and time-normalize RViz's current-time AMCL pose request."""
        if message.header.frame_id.lstrip("/") != "map":
            return
        self.latest_initial_pose_request = copy.deepcopy(message)
        self.latest_initial_pose_request_time = time.monotonic()
        # RViz stamps 2D Pose Estimate with now. The odometry TF can lag that
        # stamp slightly, so publish one corrected copy using latest-TF time.
        # The zero-stamped copy is observed here too, but is not re-published.
        if message.header.stamp.sec != 0 or message.header.stamp.nanosec != 0:
            q = message.pose.pose.orientation
            self.signals.rviz_initial_pose.emit(float(message.pose.pose.position.x), float(message.pose.pose.position.y),
                                                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            corrected = copy.deepcopy(message)
            corrected.header.stamp.sec = 0
            corrected.header.stamp.nanosec = 0
            self.initial_pose_pub.publish(corrected)

    def resend_latest_initial_pose(self) -> bool:
        """Retry the selected map pose using the latest available odom TF time."""
        message = self.latest_initial_pose_request
        if (
            message is None
            or time.monotonic() - self.latest_initial_pose_request_time > 60.0
        ):
            return False
        retry = copy.deepcopy(message)
        # A zero stamp asks AMCL's TF buffer for its latest transform. RViz's
        # current-time stamp can be tens of milliseconds newer than wheel odom.
        retry.header.stamp.sec = 0
        retry.header.stamp.nanosec = 0
        self.initial_pose_pub.publish(retry)
        return True

    def reset_ekf_pose(self, x: float = 0.0, y: float = 0.0, yaw: float = math.pi / 2.0):
        """Snap the EKF fused pose to (x, y, yaw) in the odom frame.

        robot_localization's SetPose service fully replaces the filter state,
        so after repositioning the chassis the odom origin lines up with the
        robot again and RViz's grid stays under the robot.  yaw defaults to
        +90 deg to match ekf.yaml's ``initial_state`` convention (robot nose
        points odom +Y at startup).  Returns the rclpy future, or None when
        the EKF service is not up yet.
        """
        if not self.ekf_set_pose_client.service_is_ready():
            self.signals.error.emit("EKF chưa sẵn sàng (chưa bringup?) — bỏ qua reset pose.")
            return None
        request = SetPose.Request()
        request.pose.header.frame_id = "odom"
        request.pose.header.stamp = self.get_clock().now().to_msg()
        request.pose.pose.pose.position.x = float(x)
        request.pose.pose.pose.position.y = float(y)
        request.pose.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        request.pose.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        # Tiny covariance so the filter trusts the injected pose hard and does
        # not immediately smear it back out with the next sensor batch.
        request.pose.pose.covariance[0] = 1e-6
        request.pose.pose.covariance[7] = 1e-6
        request.pose.pose.covariance[35] = 1e-6
        return self.ekf_set_pose_client.call_async(request)

    def navigate_to(
        self, x: float, y: float, theta: float, frame_id: str = "map",
        label: str = "Goal", route_complete: bool = True,
    ) -> bool:
        """Send a Nav2 NavigateToPose goal. Returns False when Nav2 is absent."""
        if not self.nav_client.server_is_ready():
            self.signals.error.emit("Nav2 chưa sẵn sàng (chưa bật Nav2?)")
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(theta) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(theta) / 2.0)
        self._route_id = str(time.time_ns())
        self._route_labels = [str(label or "Goal")]
        self._route_points = [(float(x), float(y), float(theta))]
        self._route_is_sequence = False
        self._route_complete_on_success = bool(route_complete)
        self.publish_route_status("SENDING", route_id=self._route_id, goal_label=self._route_labels[0],
                                  goal_x=float(x), goal_y=float(y))
        self._send_goal_with_preemption(
            self.nav_client, goal, self._nav_feedback, self._nav_goal_response,
            {"status": "sending", "x": float(x), "y": float(y)},
        )
        return True

    def _send_goal_with_preemption(self, client, goal, feedback_callback, response_callback, status):
        """Serialize goal replacement so RViz/dashboard goals cannot fight."""
        self._goal_generation += 1
        generation = self._goal_generation
        previous = self.nav_goal_handle
        self.nav_goal_handle = None

        def send(_future=None):
            if generation != self._goal_generation:
                return
            future = client.send_goal_async(goal, feedback_callback=feedback_callback)
            future.add_done_callback(lambda result: response_callback(result, generation))

        if previous is not None:
            try:
                previous.cancel_goal_async().add_done_callback(send)
            except Exception:  # noqa: BLE001 - still allow the replacement goal
                send()
        else:
            send()
        self.signals.navigation.emit(status)

    def on_goal_pose(self, pose: PoseStamped) -> None:
        orientation = pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        frame = pose.header.frame_id or "map"
        if frame != "map":
            self.signals.error.emit(f"Goal RViz phải ở frame map (đang nhận: {frame}).")
            return
        # ADR-146: tell the dashboard first so a running delivery loop stops its
        # bookkeeping instead of waiting forever for the preempted goal's result.
        self.signals.navigation.emit({"status": "external_goal", "detail": "Goal RViz"})
        self.navigate_to(pose.pose.position.x, pose.pose.position.y, yaw, frame, label="Goal RViz")

    def navigate_through_poses(self, poses, frame_id: str = "map", labels=None) -> bool:
        """Ask Nav2 to plan through an ordered list of map-frame poses."""
        if len(poses) < 2:
            self.signals.error.emit("Tuyến Nav2 cần ít nhất 2 goal.")
            return False
        if not self.route_client.server_is_ready():
            self.signals.error.emit(
                "Nav2 chưa cung cấp action navigate_through_poses; kiểm tra bt_navigator và Nav2."
            )
            return False
        goal = NavigateThroughPoses.Goal()
        self._route_id = str(time.time_ns())
        self._route_points = [(float(x), float(y), float(theta)) for x, y, theta in poses]
        supplied_labels = list(labels or [])
        self._route_labels = [str(supplied_labels[i]) if i < len(supplied_labels) and supplied_labels[i]
                              else f"Goal {i + 1}" for i in range(len(self._route_points))]
        self._route_last_remaining = len(self._route_points)
        self._route_is_sequence = True
        self.publish_route_status("SENDING", route_id=self._route_id,
                                  goal_label=self._route_labels[0], goal_x=self._route_points[0][0],
                                  goal_y=self._route_points[0][1], waypoint_count=len(self._route_points))
        goal.poses = []
        stamp = self.get_clock().now().to_msg()
        for x, y, theta in poses:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp = stamp
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(float(theta) / 2.0)
            pose.pose.orientation.w = math.cos(float(theta) / 2.0)
            goal.poses.append(pose)
        self._send_goal_with_preemption(
            self.route_client, goal, self._route_feedback, self._route_goal_response,
            {"status": "route_sending", "count": len(poses)},
        )
        return True

    def _route_goal_response(self, future, generation=None) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - surfaced to the dashboard
            self.signals.navigation.emit({"status": "error", "detail": str(exc)})
            self.publish_route_status("ERROR", route_id=self._route_id, detail=str(exc), indicator_on=False)
            return
        if not goal_handle.accepted:
            self.signals.navigation.emit({"status": "rejected"})
            self.publish_route_status("REJECTED", route_id=self._route_id, indicator_on=False)
            return
        if generation != self._goal_generation:
            goal_handle.cancel_goal_async()
            return
        self.nav_goal_handle = goal_handle
        self.signals.navigation.emit({"status": "route_accepted"})
        self.publish_route_status("ACTIVE", route_id=self._route_id,
                                  goal_label=self._route_labels[0] if self._route_labels else "Goal",
                                  goal_x=self._route_points[0][0] if self._route_points else None,
                                  goal_y=self._route_points[0][1] if self._route_points else None)
        goal_handle.get_result_async().add_done_callback(
            lambda result, handle=goal_handle: self._route_result(result, handle)
        )

    def _route_result(self, future, goal_handle=None) -> None:
        if goal_handle is not None and self.nav_goal_handle is not goal_handle:
            return
        self.nav_goal_handle = None
        try:
            status = int(future.result().status)
        except Exception:  # noqa: BLE001
            status = -1
        self.signals.navigation.emit({"status": "route_finished", "result": status})
        succeeded = status == GoalStatus.STATUS_SUCCEEDED
        if succeeded and self._route_points:
            index = max(0, len(self._route_points) - 1)
            x, y, _ = self._route_points[index]
            self.publish_route_status("DONE", route_id=self._route_id,
                                      goal_label=self._route_labels[index], goal_x=x, goal_y=y,
                                      reached=True, route_complete=False, indicator_on=True,
                                      indicator_label=self._route_labels[index])
            final_status = "ROUTE_DONE" if self._route_is_sequence else "DONE"
        else:
            final_status = "FAILED"
        self.publish_route_status(final_status, route_id=self._route_id, result=status,
                                  reached=succeeded, route_complete=True, indicator_on=False)

    def _route_feedback(self, feedback) -> None:
        remaining = getattr(feedback.feedback, "number_of_poses_remaining", None)
        self.signals.navigation.emit({
            "status": "route_feedback",
            "remaining": int(remaining) if remaining is not None else None,
        })
        if self._route_is_sequence and remaining is not None:
            remaining = max(0, min(len(self._route_points), int(remaining)))
            while self._route_last_remaining > remaining:
                idx = len(self._route_points) - self._route_last_remaining
                if 0 <= idx < len(self._route_points):
                    x, y, _ = self._route_points[idx]
                    label = self._route_labels[idx]
                    self.publish_route_status("DONE", route_id=self._route_id, goal_label=label,
                                              goal_x=x, goal_y=y, reached=True,
                                              indicator_on=True, indicator_label=label)
                self._route_last_remaining -= 1
            active_idx = len(self._route_points) - remaining
            if 0 <= active_idx < len(self._route_points):
                x, y, _ = self._route_points[active_idx]
                self.publish_route_status("ACTIVE", route_id=self._route_id,
                                          goal_label=self._route_labels[active_idx], goal_x=x, goal_y=y)

    def navigate_relative(self, distance_m: float, bearing_rad: float = 0.0, yaw_delta_rad: float = 0.0,
                          label: str = "Goal tương đối") -> bool:
        """Send a map-frame Nav2 goal offset from the robot's current pose.

        ``bearing_rad`` is relative to the robot (+x forward, +y left); ``yaw_delta_rad`` turns the final heading
        (ADR-031: lệnh ngắn của trợ lý AI khi đang Nav2 — Nav2 + costmap tự tránh vật, MPPI Omni đi ngang/chéo được).
        """
        if not self.nav_client.server_is_ready():
            self.signals.error.emit("Nav2 chưa sẵn sàng (hãy bật Nav2 trước khi gửi goal).")
            return False
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "base_footprint", rclpy.time.Time()
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            self.signals.error.emit(f"Chưa có TF map→base_footprint để tạo goal tương đối: {exc}")
            return False
        pose = transform.transform
        q = pose.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        from .nav_goal_math import relative_goal
        goal_x, goal_y, goal_yaw = relative_goal(pose.translation.x, pose.translation.y, yaw,
                                                 distance_m, bearing_rad, yaw_delta_rad)
        return self.navigate_to(goal_x, goal_y, goal_yaw, frame_id="map", label=label)

    def cancel_navigation(self) -> None:
        self._goal_generation += 1
        self.publish_route_status("CANCELED", route_id=self._route_id, reached=False, indicator_on=False)
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None
            self.signals.navigation.emit({"status": "cancelled"})

    def _nav_goal_response(self, future, generation=None) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - surfaced to the dashboard
            self.signals.navigation.emit({"status": "error", "detail": str(exc)})
            self.publish_route_status("ERROR", route_id=self._route_id, detail=str(exc), indicator_on=False)
            return
        if not goal_handle.accepted:
            self.signals.navigation.emit({"status": "rejected"})
            self.publish_route_status("REJECTED", route_id=self._route_id, indicator_on=False)
            return
        if generation != self._goal_generation:
            goal_handle.cancel_goal_async()
            return
        self.nav_goal_handle = goal_handle
        self.signals.navigation.emit({"status": "accepted"})
        self.publish_route_status("ACTIVE", route_id=self._route_id,
                                  goal_label=self._route_labels[0] if self._route_labels else "Goal",
                                  goal_x=self._route_points[0][0] if self._route_points else None,
                                  goal_y=self._route_points[0][1] if self._route_points else None)
        goal_handle.get_result_async().add_done_callback(
            lambda result, handle=goal_handle: self._nav_result(result, handle)
        )

    def _nav_feedback(self, feedback) -> None:
        fb = feedback.feedback
        pose = fb.current_pose.pose
        eta = getattr(fb, "estimated_time_remaining", None)
        self.signals.navigation.emit({
            "status": "feedback",
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            # ADR-031: hiện dưới bản đồ chuẩn hoá (quãng còn lại, số lần hồi phục, thời gian ước tính)
            "distance_remaining": float(getattr(fb, "distance_remaining", float("nan"))),
            "recoveries": int(getattr(fb, "number_of_recoveries", 0)),
            "eta_s": float(eta.sec + eta.nanosec * 1e-9) if eta is not None else None,
        })

    def _nav_result(self, future, goal_handle=None) -> None:
        if goal_handle is not None and self.nav_goal_handle is not goal_handle:
            return
        self.nav_goal_handle = None
        try:
            status = int(future.result().status)
        except Exception:  # noqa: BLE001
            status = -1
        self.signals.navigation.emit({"status": "finished", "result": status})
        succeeded = status == GoalStatus.STATUS_SUCCEEDED
        label = self._route_labels[0] if self._route_labels else "Goal"
        point = self._route_points[0] if self._route_points else (None, None, 0.0)
        self.publish_route_status("DONE" if succeeded else "FAILED", route_id=self._route_id,
                                  goal_label=label, goal_x=point[0], goal_y=point[1],
                                  reached=succeeded,
                                  route_complete=(succeeded and self._route_complete_on_success),
                                  indicator_on=succeeded,
                                  indicator_label=label if succeeded else "")
