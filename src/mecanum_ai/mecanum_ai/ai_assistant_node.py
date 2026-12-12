"""ai_assistant — trợ lý AI local (qwen2.5:0.5b qua Ollama) cho robot (ADR-030, chỉ trên laptop, mặc định TẮT).

AI là CỐ VẤN của controller: hiểu câu tiếng Việt → ý định JSON → ``ai_intent.validate`` (code đổi đơn vị, kẹp) →
* answer / look: trả lời (``/scene`` nhanh; ``look`` gửi ảnh camera cho model nhìn);
* move / turn: chỉ khi controller ở mode NL — Twist chậm trên ``/cmd_vel_nl`` (controller áp đúng cổng an toàn MANUAL),
  dừng theo ``/odom``; 10 lần/giây kiểm LiDAR (``motion_blocked``): lối đi bị chắn ⇒ STOP như nút đỏ;
* goto: nhờ dashboard gửi goal Nav2 tới điểm đến đã lưu (``/ai/action``) — dashboard vẫn là chủ duy nhất của goal;
* stop: STOP ngay (như nút đỏ).
Nút đỏ DỪNG KHẨN ⇒ dashboard tắt ``/ai/enabled`` ⇒ huỷ mọi việc và gỡ model khỏi GPU (trả VRAM).
"""
from __future__ import annotations

import base64
import json
import math
import os
import queue
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import rclpy
import rclpy.time
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, Int32, String

from .ai_context import NavEventMonitor, depth_front_clearance, freshness_header, start_pose_text, free_space_8dirs, fuse_obstacles, lidar_clearance, lidar_corners, lidar_clearance_text, map_summary, path_length
from .ai_intent import (CHAT_SYSTEM_PROMPT, robot_focus_reply, MAX_RUN_S, Intent, fast_reply, is_stop_command, motion_blocked,
                        needs_action, needs_fusion_context, needs_map_context, needs_obstacle_context, needs_vision,
                        parse_llm_json, parse_search_command, parse_simple_command, scene_context,
                        scene_status_context, system_prompt, twist_for, validate)
from .fusion_quality import summary_vi as fusion_summary_vi

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
BEST_EFFORT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)



def default_ollama_url() -> str:
    """Ollama chạy trên Windows: WSL gọi qua gateway mặc định (cổng 11434). ``OLLAMA_HOST`` ghi đè."""
    env = os.environ.get("MECANUM_OLLAMA_URL") or os.environ.get("OLLAMA_HOST")
    if env:
        return env if env.startswith("http") else f"http://{env}"
    try:
        from mecanum_robot.portproxy_check import windows_gateway
        gw = windows_gateway()
    except Exception:  # noqa: BLE001
        gw = None
    return f"http://{gw or '127.0.0.1'}:11434"


# Model ở lại GPU 60 phút khi AI bật (10 phút ⇒ câu đầu sau khi rảnh phải nạp lại, chậm). Tắt AI / nút đỏ vẫn gỡ ngay (unload).
KEEP_ALIVE = "60m"
SEARCH_TIMEOUT_S = 60.0       # ADR-136: tìm vật tối đa 60 s rồi dừng
SEARCH_CREEP_M = 0.35         # mỗi lần thăm dò tiến 35 cm nếu phía trước trống
SEARCH_SCAN_WZ = 0.55         # rad/s quay quét; giới hạn thấp để YOLO kịp thấy
SEARCH_CREEP_SPEED = 0.10     # m/s tiến thăm dò, chậm hơn lệnh thường


class Ollama:
    def __init__(self, url: str, model: str, num_ctx: int):
        self.url, self.model, self.num_ctx = url.rstrip("/"), model, num_ctx

    def _post(self, path: str, body: dict, timeout: float) -> dict:
        req = urllib.request.Request(f"{self.url}{path}", json.dumps(body).encode(), {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.load(r)

    def chat(self, messages: list, json_mode: bool = True, timeout: float = 60.0, num_predict: int | None = None) -> str:
        # num_predict: trả lời ngắn ⇒ nhanh hơn (người dùng thấy AI phản hồi chậm, 2026-11-18)
        body = {"model": self.model, "stream": False, "think": False, "keep_alive": KEEP_ALIVE, "messages": messages,
                "options": {"num_ctx": self.num_ctx, "temperature": 0,
                            "num_predict": num_predict or (160 if json_mode else 320)}}
        if json_mode:
            body["format"] = "json"
        return self._post("/api/chat", body, timeout)["message"]["content"]

    def load(self) -> None:
        self._post("/api/generate", {"model": self.model, "keep_alive": KEEP_ALIVE}, 120.0)

    def unload(self) -> None:
        self._post("/api/generate", {"model": self.model, "keep_alive": 0}, 30.0)


class AiAssistantNode(Node):
    def __init__(self):
        super().__init__("ai_assistant")
        self.declare_parameter("model", os.environ.get("MECANUM_AI_MODEL", "qwen2.5:0.5b"))
        self.declare_parameter("ollama_url", default_ollama_url())
        # 3072 đủ cho lời dặn + 6 lượt hội thoại; đo 2026-11-18: VRAM 5.4/6.1 GB khi app + depth + YOLO + bonsai ⇒ tiết kiệm KV.
        self.declare_parameter("num_ctx", 4096)   # ADR-037: thêm chỗ cho "Tài liệu dự án" (3072 trước đó)
        self.declare_parameter("snapshot_url", os.environ.get("MECANUM_CAMERA_HUB_SNAPSHOT",
                                                              "http://127.0.0.1:8090/snapshot"))
        self.llm = Ollama(self.get_parameter("ollama_url").value, self.get_parameter("model").value,
                          int(self.get_parameter("num_ctx").value))
        self.snapshot_url = self.get_parameter("snapshot_url").value
        # Qwen2.5:0.5B is text-only (Ollama capabilities: completion/tools, no
        # vision). Keep image paths opt-in for a future vision model; the
        # default text-only path uses /scene + LiDAR and avoids HTTP 400.
        self.vision = os.environ.get("MECANUM_AI_VISION", "0") == "1"
        self.enabled = False
        # ADR-103: nếu app được bật với MECANUM_AI=1, assistant tự nạp model
        # ngay cả khi dashboard chưa gửi /ai/enabled (tránh "đang nghe" mà AI tắt).
        self.auto_enable = (os.environ.get("MECANUM_AI", "0") == "1"
                            and os.environ.get("MECANUM_AI_ALWAYS_LISTEN", "1") != "0")
        self.auto_disabled = False
        # ADR-100: không tự đọc cảnh báo Nav2/vật cản; chỉ trả lời khi được hỏi.
        self.voice_alerts = os.environ.get("MECANUM_AI_NAV_ALERTS", "0") == "1"
        self.mode = "STOP"
        # Free-drive has no map/AMCL/Nav2: direct move/turn/stop and chat work,
        # but destination goals must be refused instead of silently asking Nav2.
        self.free_drive = os.environ.get("MECANUM_FREE_DRIVE", "0") == "1"
        self.scene, self.scene_time = None, 0.0
        # ADR-110: /scene chỉ có object sau khi qua lọc/xác nhận. Status cho biết
        # YOLO có detection thô hay không, để AI không nhầm “bị lọc” với “không thấy”.
        self.scene_status, self.scene_status_time = None, 0.0
        self.points = np.zeros((0, 2))
        self.points_time = 0.0
        self.pose = None                     # (x, y, yaw) từ /odom
        # ADR-035/039: tốc độ AI theo thanh kéo PWM chung (giống tay cầm đẩy hết cần); 100 = mức thấp nhất đến khi nhận.
        # ADR-044: lấy từ thông số xe chung (tab Thông số xe); mặc định = 60 rpm, bánh r 40 mm, nửa sải 0.2238 m.
        try:
            from mecanum_robot import vehicle_store
            _veh = vehicle_store.derived(vehicle_store.load())
        except Exception:  # noqa: BLE001
            _veh = {"max_wheel_speed_mps": 60.0 * 2.0 * math.pi * 0.040 / 60.0, "half_span_m": 0.2237575}
        self.declare_parameter("max_wheel_speed_mps", float(_veh["max_wheel_speed_mps"]))
        self.declare_parameter("half_span_m", float(_veh["half_span_m"]))
        self.slider_pwm = 100
        self.motion = None                   # dict việc đang chạy
        self.search = None                   # ADR-136: state machine tìm vật theo YOLO
        self.history: list = []              # vài lượt hội thoại gần nhất
        self.jobs: queue.Queue = queue.Queue()
        self.lock = threading.Lock()
        try:
            from mecanum_robot.camera_lidar_autocal import default_laser_in_base
            self.T_base_laser = np.asarray(default_laser_in_base())
        except Exception:  # noqa: BLE001
            self.T_base_laser = np.eye(4)
        self.reply_pub = self.create_publisher(String, "/ai/reply", RELIABLE)
        self.action_pub = self.create_publisher(String, "/ai/action", RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_nl", RELIABLE)
        self.command_pub = self.create_publisher(String, "/robot/command", RELIABLE)
        # Cờ "AI đang suy nghĩ" ⇒ scene_perception hạ YOLO 5 ⇒ 2 Hz nhường GPU (đo: YOLO 24 ⇒ 47 ms khi LLM sinh).
        self.busy_pub = self.create_publisher(Bool, "/ai/busy", LATCHED)
        # ADR-036: Nav2 tool chỉnh bản đồ nhờ AI xem map SLAM + đề xuất thông số làm sạch (ảnh qua file cục bộ, không qua DDS).
        self.map_reply_pub = self.create_publisher(String, "/ai/map/reply", RELIABLE)
        self.create_subscription(String, "/ai/map/request", self.on_map_request, RELIABLE)
        self.map_note = ""
        # ADR-037: Robot Mecanum biết dự án của chính mình — chỉ ĐỌC tài liệu/mã nguồn trong workspace.
        from .project_knowledge import ProjectKnowledge
        root = Path(os.environ.get("MECANUM_WORKSPACE", "")) if os.environ.get("MECANUM_WORKSPACE") else Path.cwd()
        if not (root / "AGENTS.md").is_file():
            root = Path.home() / "DoAn_XeTuHanh_ROS2"
        self.knowledge = ProjectKnowledge(root)
        self.create_subscription(Bool, "/ai/enabled", self.on_enabled, LATCHED)
        self.create_subscription(String, "/ai/request", self.on_request, RELIABLE)
        self.create_subscription(String, "/robot/control_mode", self.on_mode, LATCHED)
        self.create_subscription(String, "/scene", self.on_scene, RELIABLE)
        # scene_perception phát status bằng BEST_EFFORT (xem scene_perception_node.py).
        self.create_subscription(String, "/scene/status", self.on_scene_status, BEST_EFFORT)
        self.create_subscription(LaserScan, "/scan/local", self.on_scan, BEST_EFFORT)
        # 2026-11-19: đám mây depth camera (chỉ phía trước) để XÁC NHẬN vật cản cùng LiDAR.
        self.depth_front, self.depth_time = None, 0.0
        self.create_subscription(PointCloud2, "/camera/points_3d", self.on_depth_cloud, BEST_EFFORT)
        self.create_subscription(Odometry, "/odom", self.on_odom, BEST_EFFORT)
        self.create_subscription(Int32, "/robot/manual_pwm_limit", self.on_slider, RELIABLE)
        # ADR-031: bản đồ + costmap cho AI (tóm tắt bằng ai_context, không gửi lưới cho LLM)
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.local_costmap = None
        self.pose_map = None
        self.plan_len = None
        self.nav_events = NavEventMonitor()     # ADR-041: AI nói khi Nav2 gặp vật cản / đổi đường
        self.nav_status = None
        self.map_context = {}                 # từ dashboard: bản đồ đang dùng + điểm đến đã lưu
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.on_local_costmap, latched)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl_pose, RELIABLE)
        # ADR-042: vị trí realtime theo TF map→base_footprint (AMCL hoặc SLAM); nhớ vị trí ban đầu (2D Pose Estimate).
        import tf2_ros
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pose_map_time = 0.0
        self.start_pose = None                 # dict x, y, yaw, time, source
        self.odom_start = None
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initial_pose, RELIABLE)
        self.create_subscription(NavPath, "/plan", self.on_plan, RELIABLE)
        self.path_status = None                  # ADR-048: lộ trình còn trống? (đối chiếu bản đồ)
        self.create_subscription(String, "/perception/path_status", self.on_path_status, RELIABLE)
        self.create_subscription(String, "/robot/nav2/route_status", self.on_route_status, RELIABLE)
        self.create_subscription(String, "/ai/context", self.on_map_context, latched)
        # ADR-107: AI đọc tóm tắt fusion, không đọc raw point cloud/grid.
        self.fusion_status = None
        self.fusion_time = 0.0
        # depth_3d publish BEST_EFFORT; dùng RELIABLE sẽ không nhận được gì.
        self.create_subscription(String, "/camera/depth_3d/status", self.on_fusion_status, BEST_EFFORT)
        self.create_timer(0.1, self.motion_tick)
        threading.Thread(target=self.worker, daemon=True).start()
        if self.auto_enable:
            self.on_enabled(Bool(data=True))
            self.get_logger().info(f"Trợ lý AI: {self.llm.model} @ {self.llm.url} — tự bật (MECANUM_AI=1)")
        else:
            self.get_logger().info(f"Trợ lý AI: {self.llm.model} @ {self.llm.url} (chờ nút AI trên dashboard)")

    # ------------------------------------------------------------------ vào
    def on_enabled(self, msg: Bool) -> None:
        want = bool(msg.data)
        if want == self.enabled:
            return
        # true từ dashboard (người dùng bấm AI) được phép reset auto-disabled.
        self.auto_disabled = not want
        self.enabled = want
        if self.enabled:
            # ADR-100: chỉ cập nhật trạng thái, không tự nói/không tự chào.
            self.reply("", status="loading")
            self.jobs.put(("load", None))
            self.get_logger().info("AI assistant đã bật — đang nạp model")
        else:
            self.cancel_motion("AI đã tắt")
            self.cancel_search("AI đã tắt")
            self.history.clear()
            self.jobs.put(("unload", None))
            self.get_logger().info("AI assistant đã tắt")

    def on_mode(self, msg: String) -> None:
        self.mode = msg.data.strip().upper()
        if self.motion and self.mode != "NL":
            self.cancel_motion(f"chế độ chuyển sang {self.mode}")
        if self.search and self.mode != "NL":
            self.cancel_search(f"chế độ chuyển sang {self.mode}")

    def on_scene(self, msg: String) -> None:
        try:
            self.scene, self.scene_time = json.loads(msg.data), time.monotonic()
        except json.JSONDecodeError:
            return
        if self.nav_events_active():
            self.say_nav_events(self.nav_events.scene(self.scene, self.scene_time))

    def on_scene_status(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(status, dict):
            return
        old = self.scene_status or {}
        self.scene_status, self.scene_status_time = status, time.monotonic()
        # Không log mỗi khung (2 Hz); chỉ khi detection thô thay đổi hoặc lỗi mới.
        if (not old or old.get("raw_detections") != status.get("raw_detections")
                or old.get("confirmed_detections") != status.get("confirmed_detections")
                or old.get("error") != status.get("error")):
            best = status.get("best_raw") or []
            best_text = ",".join(f"{x.get('label')}:{x.get('score')}" for x in best[:3]) or "-"
            self.get_logger().info(
                "YOLO status: raw=%s pre=%s confirm=%s objects=%s best=%s frame=%ss model=%sms%s" % (
                    status.get("raw_detections", "?"), status.get("prefilter_detections", "?"),
                    status.get("confirmed_detections", "?"), status.get("objects", "?"),
                    best_text, status.get("frame_age_s", "?"), status.get("model_ms", "?"),
                    f" error={status['error']}" if status.get("error") else ""))

    def on_path_status(self, msg: String) -> None:
        try:
            self.path_status = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if self.nav_events_active():
            self.say_nav_events(self.nav_events.path_status(self.path_status, time.monotonic()))

    def nav_events_active(self) -> bool:
        # ADR-100: mặc định TẮT. Chỉ bật có chủ ý bằng MECANUM_AI_NAV_ALERTS=1.
        return bool(self.voice_alerts and self.enabled and self.mode == "NAV")

    def say_nav_events(self, events) -> None:
        for kind, text in events:
            self.reply(text, status="ok", intent="nav_event", event=kind)

    def on_scan(self, msg: LaserScan) -> None:
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(r.size) * msg.angle_increment
        ok = np.isfinite(r) & (r >= max(msg.range_min, 0.05)) & (r <= msg.range_max)
        pts = np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum()), np.ones(ok.sum())])
        base = (self.T_base_laser @ pts.T).T[:, :2]
        with self.lock:
            self.points, self.points_time = base, time.monotonic()

    def on_slider(self, msg: Int32) -> None:
        self.slider_pwm = max(100, min(200, int(msg.data)))

    def motion_twist(self, it: Intent) -> tuple[float, float, float]:
        return twist_for(it, self.slider_pwm, float(self.get_parameter("max_wheel_speed_mps").value),
                         float(self.get_parameter("half_span_m").value))

    def on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.pose_time = time.monotonic()
        if self.odom_start is None:
            self.odom_start = self.pose

    def on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """2D Pose Estimate (RViz/dashboard) ⇒ vị trí ban đầu mới (dashboard cũng lưu theo map vào start_poses.json)."""
        if msg.header.frame_id.lstrip("/") != "map":
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.start_pose = {"x": p.x, "y": p.y, "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                           "time": time.time(), "source": "2D Pose Estimate"}

    def current_map_pose(self):
        """(x, y, yaw) trên map lúc này + tuổi (s): TF map→base_footprint, dự phòng /amcl_pose."""
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            t, q = tf.transform.translation, tf.transform.rotation
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            age = max(0.0, time.time() - stamp) if stamp > 0 else 0.0
            return (t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))), age
        except Exception:  # noqa: BLE001 — chưa có map→odom (chưa định vị)
            if self.pose_map is not None and self.pose_map_time:
                return self.pose_map, time.monotonic() - self.pose_map_time
            return None, None

    def remembered_start_pose(self):
        if self.start_pose is not None:
            return self.start_pose
        try:
            from mecanum_robot import start_pose_store
            return start_pose_store.load(self.map_context.get("map"))
        except Exception:  # noqa: BLE001
            return None

    def on_local_costmap(self, msg: OccupancyGrid) -> None:
        self.local_costmap = msg

    def on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose_map = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.pose_map_time = time.monotonic()

    def on_plan(self, msg: NavPath) -> None:
        self.plan_len = path_length([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        if self.nav_events_active():
            self.say_nav_events(self.nav_events.plan(self.plan_len, time.monotonic()))
        else:
            self.nav_events.reset_plan()

    def on_route_status(self, msg: String) -> None:
        try:
            self.nav_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def on_map_context(self, msg: String) -> None:
        try:
            self.map_context = json.loads(msg.data) or {}
        except json.JSONDecodeError:
            pass

    def on_fusion_status(self, msg: String) -> None:
        try:
            self.fusion_status = json.loads(msg.data) or {}
            self.fusion_time = time.monotonic()
        except json.JSONDecodeError:
            pass

    def map_context_text(self) -> str:
        free = None
        cm, pose = self.local_costmap, self.pose
        if cm is not None and pose is not None and cm.info.width and cm.info.height:
            levels = np.asarray(cm.data, dtype=np.int16).reshape(cm.info.height, cm.info.width)
            free = free_space_8dirs(levels, cm.info.resolution, (cm.info.origin.position.x, cm.info.origin.position.y), pose)
        dests = [(d["label"], float(d["x"]), float(d["y"])) for d in self.map_context.get("destinations", [])
                 if {"label", "x", "y"} <= set(d)]
        text = map_summary(self.pose_map, dests, self.nav_status, free, self.plan_len)
        if self.map_note:      # nhận xét gần nhất của AI khi xem map trong tool chỉnh bản đồ (ADR-036)
            text += f" Nhận xét bản đồ (tool chỉnh bản đồ): {self.map_note}"
        return text

    def on_request(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            return
        if not self.enabled:
            if self.auto_enable and not self.auto_disabled:
                self.get_logger().info("Voice request khi AI chưa bật — tự bật lại")
                self.on_enabled(Bool(data=True))
            else:
                self.reply("AI đang tắt — bấm nút AI trên dashboard để bật.", status="off")
                return
        # "dừng" phải nhanh nhất có thể: không chờ LLM.
        if is_stop_command(text):
            self.emergency_stop("bạn yêu cầu dừng")
            return
        self.get_logger().info(f"Nhận yêu cầu AI: {text[:120]}")
        self.jobs.put(("ask", text))

    # ------------------------------------------------------------------ ra
    def reply(self, say: str, status: str = "ok", **extra) -> None:
        if say:
            self.get_logger().info(f"AI reply [{status}]: {say[:120]}")
        self.reply_pub.publish(String(data=json.dumps({"say": say, "status": status, "time": time.time(), **extra},
                                                      ensure_ascii=False)))

    def emergency_stop(self, reason: str) -> None:
        """Như nút đỏ: STOP tới controller ngay + nhờ dashboard đồng bộ trạng thái."""
        self.cmd_pub.publish(Twist())
        self.command_pub.publish(String(data=json.dumps({"target": "both", "command": "STOP"}, separators=(",", ":"))))
        self.action_pub.publish(String(data=json.dumps({"type": "estop", "reason": reason}, ensure_ascii=False)))
        self.motion = None
        self.search = None
        self.reply(f"Đã DỪNG: {reason}.", status="stopped")

    # ------------------------------------------------------------------ LLM (luồng riêng, không chặn ROS)
    def stations(self) -> list[str]:
        if self.map_context.get("destinations"):        # điểm đến của bản đồ ĐANG dùng (dashboard gửi)
            return [str(d["label"]) for d in self.map_context["destinations"] if "label" in d]
        names = []
        for f in sorted(Path.home().joinpath("maps").glob("*_destinations.json")):
            try:
                names += [str(d["label"]) for d in json.loads(f.read_text(encoding="utf-8"))]
            except (OSError, ValueError, KeyError, TypeError):
                pass
        return sorted(set(names))

    def worker(self) -> None:
        while rclpy.ok():
            kind, arg = self.jobs.get()
            try:
                if kind == "load":
                    t = time.monotonic()
                    self.llm.load()
                    # Khởi động nóng: Ollama giữ KV của phần lời dặn hệ thống ⇒ câu hỏi đầu tiên không chậm 5 s (đo 2026-11-18).
                    try:
                        self.llm.chat([{"role": "system", "content": system_prompt(self.stations())},
                                       {"role": "user", "content": "Yêu cầu hiện tại: xin chào"}])
                    except Exception:  # noqa: BLE001
                        pass
                    # ADR-100: không chào/không nói khi nạp model; chỉ báo chip.
                    self.reply("", status="ready")
                elif kind == "map":
                    self.busy_pub.publish(Bool(data=True))
                    try:
                        self.handle_map(arg)
                    finally:
                        self.busy_pub.publish(Bool(data=False))
                elif kind == "unload":
                    self.llm.unload()
                elif kind == "ask" and self.enabled:
                    self.busy_pub.publish(Bool(data=True))
                    try:
                        self.handle_request(arg)
                    finally:
                        self.busy_pub.publish(Bool(data=False))
            except Exception as exc:  # noqa: BLE001 — không để luồng chết
                self.reply(f"Lỗi khi gọi AI ({self.llm.url}): {str(exc)[:160]}. Ollama trên Windows đã chạy chưa?",
                           status="error")

    def on_map_request(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(data, dict):
            self.jobs.put(("map", data))

    def handle_map(self, data: dict) -> None:
        """tool chỉnh bản đồ: ảnh map (file trong ~/.cache/mecanum_robot) + số liệu ⇒ nhận xét + thông số làm sạch (JSON)."""
        from .map_prompt import map_system_prompt, map_user_prompt
        req_id = data.get("id")
        cache = (Path.home() / ".cache" / "mecanum_robot").resolve()
        images = []
        try:
            path = Path(str(data.get("image", ""))).expanduser().resolve()
            if cache in path.parents and path.is_file():
                import cv2
                im = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
                scale = 448.0 / max(im.shape)
                if scale < 1.0:
                    im = cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                images = [base64.b64encode(cv2.imencode(".png", im)[1].tobytes()).decode()]
        except Exception:  # noqa: BLE001 — không có ảnh ⇒ chỉ dùng số liệu
            images = []
        if not self.vision:
            images = []          # qwen2.5:0.5b không nhận ảnh; dùng stats_text
        user = {"role": "user", "content": map_user_prompt(str(data.get("request", "")), str(data.get("stats_text", "")),
                                                          data.get("params") or {})}
        if images:
            user["images"] = images
        t = time.monotonic()
        try:
            text = self.llm.chat([{"role": "system", "content": map_system_prompt()}, user], json_mode=True,
                                 timeout=120.0, num_predict=320)
            out = {"id": req_id, "raw": text, "latency_s": round(time.monotonic() - t, 1), "status": "ok"}
            try:
                parsed = json.loads(text)
                self.map_note = str(parsed.get("comment", ""))[:240] if isinstance(parsed, dict) else ""
            except json.JSONDecodeError:
                pass
        except Exception as exc:  # noqa: BLE001
            out = {"id": req_id, "status": "error", "error": f"{str(exc)[:160]} (Ollama trên Windows đã chạy chưa?)"}
        self.map_reply_pub.publish(String(data=json.dumps(out, ensure_ascii=False)))

    def nav_state(self) -> str:
        """NAV2 / FREE / STOP / UNKNOWN từ mode controller hiện tại."""
        if self.mode == "NAV":
            return "NAV2"
        if self.mode in ("MANUAL", "AUTO", "NL"):
            return "FREE"
        if self.mode == "STOP":
            return "STOP"
        return "UNKNOWN"

    def _mode_prefix(self) -> str:
        return {
            "NAV2": "Robot đang chạy Nav2. ",
            "FREE": "Robot đang ở chế độ tự do. ",
            "STOP": "Robot đang dừng. ",
            "UNKNOWN": "Chưa xác định được chế độ điều khiển. ",
        }[self.nav_state()]

    def sensor_answer(self, text: str) -> str:
        """Trả lời vật cản trực tiếp từ /scene + LiDAR; không để LLM đoán.

        Camera+YOLO là nguồn nhãn DUY NHẤT cho vật phía trước. Kể cả khi
        depth/LiDAR chưa cho x/y/distance, nhãn YOLO vẫn là dữ liệu camera
        thật: phải nói “camera thấy …”, chỉ không được bịa khoảng cách.
        LiDAR 360° chỉ biết hiện diện/hướng/khoảng cách, không biết tên.
        """
        prefix = self._mode_prefix()
        now = time.monotonic()
        scene = self.scene if self.scene and now - self.scene_time < 3.0 else None
        status = getattr(self, "scene_status", None)
        status_time = getattr(self, "scene_status_time", 0.0)
        status = status if status and now - status_time < 5.0 else None
        side_question = any(w in text.lower() for w in ("xung quanh", "bên trái", "bên phải", "phía sau", "sau lưng"))
        if scene:
            objects = scene.get("objects") or []
            # Camera chỉ nhìn phía trước ⇒ mọi box YOLO đều là vật phía trước.
            # Không lọc theo x_m/y_m: thiếu 3D không có nghĩa là YOLO không thấy.
            front_any = list(objects)
            front = [o for o in objects if o.get("distance_m") is not None]
            if front and not side_question:
                o = min(front, key=lambda item: float(item.get("distance_m") or 999.0))
                name = str(o.get("label_vi") or o.get("label") or "vật")
                certain = o.get("certain", True)
                d = float(o["distance_m"])
                if not certain:
                    # ADR-109: YOLO chưa chắc thì KHÔNG gọi tên; chỉ báo vật.
                    return (f"{prefix}Phía trước có vật chưa xác nhận loại, "
                            f"cách robot khoảng {d:.2f} m ({d * 100:.0f} cm).")
                return f"{prefix}Phía trước có {name}, cách robot khoảng {d:.2f} m ({d * 100:.0f} cm)."
            if front_any and not side_question:
                o = front_any[0]
                who = ("vật chưa xác nhận loại" if not o.get("certain", True)
                       else str(o.get("label_vi") or o.get("label") or "vật"))
                lidar = scene.get("lidar") or {}
                nearest = lidar.get("nearest")
                if nearest:
                    # Nhãn đến từ camera; số mét đến từ LiDAR trong khung. Không
                    # khẳng định hai thứ chắc chắn là cùng một vật khi thiếu 3D.
                    d = float(nearest.get("d", 0.0))
                    return (f"{prefix}Camera/YOLO thấy {who} phía trước. LiDAR thấy vật gần nhất "
                            f"cách mũi xe khoảng {d:.2f} m ({d * 100:.0f} cm), nhưng chưa chắc cùng một vật.")
                return f"{prefix}Camera/YOLO thấy {who} phía trước nhưng chưa xác định được khoảng cách 3D."
            lidar = scene.get("lidar") or {}
            nearest = lidar.get("nearest")
            if nearest and not side_question:
                d = float(nearest.get("d", 0.0))
                q = str(scene.get("image_quality") or "tốt")
                raw = (status.get("raw_detections") if status and status.get("raw_detections") is not None
                       else scene.get("raw_detections"))
                if q != "tốt":
                    why = f"Ảnh camera {q} nên chưa nhận diện được vật."
                elif raw == 0:
                    why = "Camera/YOLO không phát hiện vật nào trong khung."
                elif raw is not None and int(raw) > 0:
                    why = "Camera/YOLO có detection nhưng chưa xác nhận được vật."
                else:
                    why = "Camera/YOLO chưa xác nhận được vật."
                return (f"{prefix}{why} LiDAR thấy vật cách mũi xe "
                        f"khoảng {d:.2f} m ({d * 100:.0f} cm).")
        if side_question:
            if self.points_time and now - self.points_time < 1.0:
                return f"{prefix}{self.lidar_text()}"
            return f"{prefix}Chưa có dữ liệu LiDAR 360° mới để xác định vật cản xung quanh."
        if status:
            if status.get("error"):
                why = f"Camera/YOLO lỗi: {str(status['error'])[:120]}."
            elif status.get("raw_detections") == 0:
                why = "Camera/YOLO không phát hiện vật nào trong khung."
            elif int(status.get("raw_detections") or 0) > 0:
                why = "Camera/YOLO có detection nhưng chưa có /scene mới để xác nhận."
            else:
                why = "Camera/YOLO chưa có /scene mới."
            if self.points_time and now - self.points_time < 1.0:
                return f"{prefix}{why} {self.lidar_text()}"
            return f"{prefix}{why} Chưa có dữ liệu LiDAR mới."
        if self.points_time and now - self.points_time < 1.0:
            return f"{prefix}{self.lidar_text()}"
        return f"{prefix}Chưa có dữ liệu camera/LiDAR mới để xác định vật cản."

    def handle_chat(self, text: str) -> None:
        """Hội thoại tự nhiên: không JSON, không cảm biến, không báo cáo robot."""
        messages = [{"role": "system", "content": CHAT_SYSTEM_PROMPT}]
        messages += self.history[-8:]
        messages.append({"role": "user", "content": text})
        t = time.monotonic()
        raw = self.llm.chat(messages, json_mode=False, timeout=90.0, num_predict=320)
        say = str(raw or "").strip()
        if not say:
            say = "Mình chưa nghe rõ, bạn nói lại giúp mình nhé."
        latency = round(time.monotonic() - t, 2)
        self.reply(say, intent="chat", latency_s=latency)
        self.history += [{"role": "user", "content": text},
                         {"role": "assistant", "content": say[:800]}]
        self.history = self.history[-16:]

    def handle_request(self, text: str) -> None:
        quick = fast_reply(text)
        if quick:
            self.reply(quick, intent="answer", latency_s=0.0)
            return
        # ADR-136: "tìm <đồ vật>" là state machine tất định, không qua LLM.
        search = parse_search_command(text)
        if search is not None:
            self.act(search, 0.0)
            return
        # ADR-135: lệnh đơn giản đi đường tất định, không để LLM đổi "20 cm"
        # thành "20 m". An toàn (LiDAR/mode) vẫn nằm trong start_motion.
        simple = parse_simple_command(text)
        if simple is not None:
            self.act(simple, 0.0)
            return
        # ADR-108: câu hỏi vật cản/khoảng cách trả lời tất định từ camera+YOLO
        # + LiDAR, không để LLM bịa hoặc lẫn lịch sử vị trí.
        if (needs_obstacle_context(text) and not needs_action(text)
                and not needs_map_context(text)):
            self.reply(self.sensor_answer(text), intent="answer", latency_s=0.0)
            return
        # ADR-106: câu chat thường đi đường hội thoại tự nhiên, không JSON,
        # không LiDAR/map, không bị ép trả lời theo khuôn robot.
        if not (needs_action(text) or needs_obstacle_context(text) or needs_map_context(text)
                or needs_vision(text) or needs_fusion_context(text)):
            # ADR-141: chỉ tập trung việc robot — câu ngoài lề trả lời ngắn cố định, không gọi LLM (bớt trả lời dài/nhầm).
            if os.environ.get("MECANUM_AI_ROBOT_FOCUS", "0") == "1":
                focus = robot_focus_reply(text)
                if focus:
                    self.reply(focus, intent="off_topic", latency_s=0.0)
                    return
            self.handle_chat(text)
            return
        stations = self.stations()
        now = time.monotonic()
        # ADR-100: chỉ lấy đúng ngữ cảnh câu hỏi cần.
        obstacle = needs_obstacle_context(text)
        map_q = needs_map_context(text)
        visual = needs_vision(text)
        fusion_q = needs_fusion_context(text)
        live_pose, pose_age = (None, None)
        if map_q or obstacle:
            live_pose, pose_age = self.current_map_pose()
            if live_pose is not None:
                self.pose_map = live_pose
        parts = [f"Chế độ controller: {self.mode}."]
        if obstacle or visual:
            parts.append(scene_context(self.scene, now - self.scene_time if self.scene_time else None))
            status_age = now - self.scene_status_time if getattr(self, "scene_status_time", 0.0) else None
            status_text = scene_status_context(getattr(self, "scene_status", None), status_age)
            if status_text:
                parts.append(status_text)
            parts.append(freshness_header(time.time(), {
                "LiDAR": now - self.points_time if self.points_time else None,
                "camera/YOLO": now - self.scene_time if self.scene_time else None,
                "vị trí bản đồ": pose_age}))
        if obstacle:
            parts.append(self.lidar_text())
        if map_q:
            parts.append(self.map_context_text())
            parts.append(start_pose_text(self.remembered_start_pose(), live_pose, self.pose, self.odom_start))
        if fusion_q:
            fresh = self.fusion_time and now - self.fusion_time < 5.0
            parts.append(fusion_summary_vi(self.fusion_status if fresh else None))
        ps = self.path_status
        if obstacle and ps and time.time() - float(ps.get("time", 0)) < 2.0 and ps.get("has_plan"):
            parts.append(
                "Lộ trình Nav2 phía trước (đối chiếu bản đồ): TRỐNG." if ps.get("clear") else
                f"Lộ trình Nav2 phía trước BỊ CHẶN bởi vật mới không có trong bản đồ, cách {ps.get('blocked_at_m', 0):.1f} m "
                f"(xác nhận: {', '.join(ps.get('sources') or [])})."
            )
        state = " ".join(p for p in parts if p)
        try:
            docs = self.knowledge.context(text)
        except Exception:  # noqa: BLE001 — thiếu tài liệu không được làm hỏng câu trả lời
            docs = ""
        if docs:
            state += f"\n{docs}"
        # Câu hỏi ĐẦU TIÊN, ngữ cảnh sau; chỉ 2 lượt gần nhất.
        user = {"role": "user", "content": f"Yêu cầu hiện tại: {text}\n---\nNgữ cảnh hiện tại: {state}"}
        # ADR-099: chỉ gửi ảnh cho câu hỏi thị giác. Ảnh 448×336 tốn ~1.6 s và
        # làm mọi câu chat thường chậm; câu trạng thái/vị trí dùng /scene + LiDAR.
        image = self.camera_frame_b64() if (visual and self.vision) else None
        self._last_had_image = image is not None
        if image is not None:
            user["images"] = [image]
            user["content"] += ("\nẢnh kèm theo là camera phía trước của bạn NGAY LÚC NÀY: dùng nó cho câu hỏi thị giác "
                                "(trả lời bằng answer, không cần look); mô tả đúng ảnh, không bịa.")
        else:
            user["content"] += ("\nKhông có ảnh kèm theo. Không mô tả ảnh; chỉ trả lời từ dữ liệu cảm biến /scene và LiDAR ở trên.")
        user["content"] += ("\nCHỈ trả lời đúng câu hỏi hiện tại. KHÔNG tự thêm cảnh báo vật cản/khoảng cách/vị trí/an toàn nếu người dùng không hỏi; "
                            "không mở đầu bằng báo cáo cảm biến. Không tự chào khi AI bật."
                            "\nHỏi về vật cản/khoảng cách ⇒ trả lời ĐÚNG hướng được hỏi: 'phía trước' chỉ dùng dòng PHÍA TRƯỚC (LiDAR + camera); "
                            "trái/phải/sau/các góc dùng dòng tương ứng (chỉ LiDAR, camera không nhìn tới). Nói số mét và nguồn xác nhận; "
                            "không tự ước lượng khoảng cách từ ảnh; không lấy số của hướng khác. Có vị trí bản đồ thì nói robot đang ở đâu."
                            "\nREALTIME: mọi con số vị trí/khoảng cách/vật cản CHỈ lấy từ 'Dữ liệu cảm biến lúc này' ở trên — KHÔNG lấy từ các câu "
                            "trả lời trước (robot có thể đã bị dời chỗ). Nguồn nào 'không có' ⇒ nói chưa có dữ liệu, không đoán."
                            "\nNHÃN VẬT THỂ: YOLO là nguồn nhãn DUY NHẤT cho vật phía trước; LiDAR không biết tên/hình dạng. "
                            "Nếu 'Cảnh' có object YOLO nhưng chưa có distance_m thì vẫn nói camera thấy vật đó, chỉ nói chưa có khoảng cách 3D — "
                            "KHÔNG được nói YOLO không thấy. Vật 'certain=false' hoặc 'có thể là' KHÔNG được khẳng định là người/ghế; "
                            "hãy nói 'có thể' hoặc 'chưa xác nhận'. Nếu có status YOLO raw_detections=0 thì mới nói YOLO không phát hiện; "
                            "raw_detections>0 mà objects=0 là có detection nhưng chưa qua lọc, không phải camera trống."
                            "\nHỏi 'đang ở đâu' / 'vị trí ban đầu' ⇒ đọc vị trí hiện tại trong 'Bản đồ: robot tại …' VÀ câu 'Vị trí ban đầu …' "
                            "(toạ độ, nguồn 2D Pose Estimate, khoảng cách từ đó tới chỗ hiện tại).")
        messages = [{"role": "system", "content": system_prompt(stations)}] + self.history[-6:] + [user]
        t = time.monotonic()
        raw = parse_llm_json(self.llm.chat(messages))
        intent = validate(raw, stations)
        stamp = time.strftime("%H:%M:%S")
        # Lịch sử chỉ giữ ý chính; ghi rõ giờ ⇒ model không lặp số liệu cũ khi robot đã bị dời (ADR-042).
        self.history += [{"role": "user", "content": f"(lúc {stamp}) {text}"},
                         {"role": "assistant", "content": json.dumps({"intent": raw.get("intent") if isinstance(raw, dict) else None,
                                                                      "say": intent.say, "ghi_chu": f"trả lời lúc {stamp} — số liệu có thể đã cũ"},
                                                                     ensure_ascii=False)}]
        latency = round(time.monotonic() - t, 2)
        self.act(intent, latency)

    def act(self, it: Intent, latency: float) -> None:
        info = {"intent": it.kind, "latency_s": latency}
        if it.kind in ("answer", "invalid"):
            self.reply(it.say or "…", **info)
        elif it.kind == "stop":
            self.emergency_stop("AI hiểu là bạn muốn dừng")
        elif it.kind == "look":
            if getattr(self, "_last_had_image", False) and it.say:
                self.reply(it.say, **info)          # đã nhìn ảnh trong cùng lượt ⇒ không gọi lần hai
            else:
                self.look(it.say)
        elif it.kind == "goto":
            if self.free_drive:
                self.reply(
                    "Free-drive không có bản đồ/AMCL/Nav2 nên mình không đi tới điểm đến được. "
                    "Chỉ hỗ trợ tiến/lùi/trái/phải/chéo, quay và dừng.",
                    status="refused", **info,
                )
                return
            self.action_pub.publish(String(data=json.dumps({"type": "goto", "label": it.station}, ensure_ascii=False)))
            self.reply(f"Nhờ Nav2 đưa robot tới “{it.station}”.", station=it.station, **info)
        elif it.kind in ("move", "turn"):
            self.start_motion(it, info)
        elif it.kind == "search":
            self.start_search(it, info)

    def on_depth_cloud(self, msg: PointCloud2) -> None:
        try:
            step = max(3, int(msg.point_step) // 4)
            pts = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(-1, step)[:, :3]
        except ValueError:
            return
        self.depth_front, self.depth_time = depth_front_clearance(pts), time.monotonic()

    def lidar_text(self) -> str:
        """Vật cản quanh robot cho prompt: phía trước = LiDAR + camera (depth, chấm LiDAR trong khung, tên vật YOLO);
        trái/phải/sau + 4 góc = chỉ LiDAR 360° (camera không nhìn tới). Scan cũ hơn 1 s ⇒ báo không có."""
        with self.lock:
            pts, age = self.points.copy(), time.monotonic() - self.points_time
        if self.points_time == 0.0 or age > 1.0:
            return "LiDAR quanh xe: chưa có scan mới — không xác nhận được vật cản."
        scene_fresh = self.scene and time.monotonic() - self.scene_time < 3.0
        cam_view = self.scene.get("lidar") if scene_fresh else None
        # ADR-110: nhãn YOLO là dữ liệu camera phía trước; không yêu cầu x_m.
        # Chỉ đưa nhãn đã xác nhận, không để vật uncertain lọt vào câu trả lời.
        yolo = [o.get("label_vi") or o.get("label") for o in (self.scene.get("objects") or [])
                if scene_fresh and o.get("certain", True)] if scene_fresh else []
        depth = self.depth_front if time.monotonic() - self.depth_time < 5.0 else None
        return fuse_obstacles(lidar_clearance(pts), depth, cam_view, yolo, corners=lidar_corners(pts))

    def camera_frame_b64(self, size=(448, 336), timeout: float = 1.0):
        """Khung camera mới nhất từ camera_hub (ảnh qua HTTP cục bộ, không qua DDS) ⇒ JPEG base64 thu nhỏ, hoặc None."""
        try:
            with urllib.request.urlopen(self.snapshot_url, timeout=timeout) as r:
                jpg = r.read()
            import cv2
            im = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if im is None:
                return None
            jpg = cv2.imencode(".jpg", cv2.resize(im, size, interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 85])[1]
            return base64.b64encode(jpg.tobytes()).decode()
        except Exception:  # noqa: BLE001 — camera tắt/hub chưa chạy ⇒ trả lời bằng chữ
            return None

    def look(self, hint: str) -> None:
        if not self.vision:
            # Qwen2.5:0.5B không có vision; trả lời từ YOLO/LiDAR thay vì
            # gửi ảnh (Ollama sẽ trả HTTP 400).
            self.reply(self.sensor_answer("phía trước có gì"), intent="look", latency_s=0.0)
            return
        self.reply("Mình đang nhìn camera…", status="thinking")
        with urllib.request.urlopen(self.snapshot_url, timeout=2.0) as r:
            jpg = r.read()
        try:  # 640×480 ⇒ 448×336: ít token ảnh hơn ⇒ nhanh hơn, ít VRAM hơn (đủ để nhận vật)
            import cv2
            im = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            jpg = cv2.imencode(".jpg", cv2.resize(im, (448, 336), interpolation=cv2.INTER_AREA),
                               [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
        except Exception:  # noqa: BLE001 — thiếu cv2 ⇒ gửi ảnh gốc
            pass
        img = base64.b64encode(jpg).decode()
        t = time.monotonic()
        text = self.llm.chat([{"role": "user", "images": [img],
                               "content": "Bạn là Robot Mecanum; đây là ảnh từ camera của chính bạn. Xưng 'mình', "
                                          "kể ngắn gọn bằng tiếng Việt các vật mình nhìn thấy và lối đi phía trước có trống không."}], json_mode=False, timeout=120.0)
        self.reply(text.strip(), intent="look", latency_s=round(time.monotonic() - t, 1))

    # ------------------------------------------------------------------ chuyển động (timer 10 Hz trong executor ROS)
    def _fresh_depth(self):
        return self.depth_front if time.monotonic() - self.depth_time < 1.5 else None

    def _camera_objects(self):
        if self.scene and time.monotonic() - self.scene_time < 2.0:
            return self.scene.get("objects") or []
        return None

    def _fused_block(self, it: Intent, speed: float | None, exclude_label: str = "") -> str:
        """Cổng an toàn dùng chung: LiDAR + depth camera + YOLO 3D."""
        with self.lock:
            pts, fresh = self.points.copy(), time.monotonic() - self.points_time < 0.5
        if not fresh:
            return "mất dữ liệu LiDAR"
        person = bool(self.scene and self.scene.get("person_near")
                      and time.monotonic() - self.scene_time < 2.0)
        return motion_blocked(it, pts, person, speed, self._fresh_depth(),
                              self._camera_objects(), exclude_label)

    def _finish_search(self, say: str, status: str = "done") -> None:
        self.cmd_pub.publish(Twist())
        self.search = None
        self.reply(say, status=status)

    def start_search(self, it: Intent, info: dict) -> None:
        if self.mode == "NAV":
            self.reply("Đang Nav2 nên mình không tự tìm vật; hãy chuyển sang AI tự do.", status="refused", **info)
            return
        if self.mode != "NL":
            self.reply(f"Chưa thể tìm vật: controller đang ở {self.mode}. Bấm AI để chuyển NL.", status="refused", **info)
            return
        if self.pose is None or time.monotonic() - getattr(self, "pose_time", 0.0) > 1.0:
            self.reply("Chưa có odometry/IMU mới — không tìm vật.", status="refused", **info)
            return
        with self.lock:
            fresh = time.monotonic() - self.points_time < 0.5
        if not fresh:
            self.reply("Chưa có LiDAR mới — không tìm vật.", status="refused", **info)
            return
        if not self.scene or time.monotonic() - self.scene_time > 2.0:
            self.reply("Chưa có camera/YOLO mới — không tìm vật.", status="refused", **info)
            return
        if self.motion:
            self.cancel_motion("chuyển sang tìm vật")
        self.search = {
            "intent": it,
            "target": it.target_label,
            "name": it.target,
            "phase": "scan",
            "t0": time.monotonic(),
            "deadline": time.monotonic() + SEARCH_TIMEOUT_S,
            "yaw_last": self.pose[2],
            "swept": 0.0,
            "seen": 0,
            "creep_start": None,
        }
        self.cmd_pub.publish(Twist())
        self.reply(f"Đang tìm {it.target} quanh đây. Mình sẽ quay quét camera, "
                   f"tiến thăm dò nếu chưa thấy, tối đa {SEARCH_TIMEOUT_S:.0f} giây.",
                   status="moving", **info)

    def cancel_search(self, reason: str) -> None:
        if not self.search:
            return
        self.cmd_pub.publish(Twist())
        self.search = None
        self.reply(f"Đã dừng tìm vật: {reason}.", status="stopped")

    def _search_target_seen(self):
        if not self.scene or time.monotonic() - self.scene_time > 1.5:
            return None
        target = (self.search or {}).get("target", "")
        for obj in self.scene.get("objects") or []:
            if (isinstance(obj, dict) and obj.get("certain", True)
                    and str(obj.get("label", "")) == target):
                return obj
        return None

    def search_tick(self) -> None:
        s = self.search
        if not s:
            return
        if self.mode != "NL" or not self.enabled:
            self._finish_search("Mình dừng tìm vật vì AI không còn ở mode NL.", status="stopped")
            return
        now = time.monotonic()
        if now > s["deadline"]:
            self._finish_search(f"Mình chưa tìm thấy {s['name']} sau {SEARCH_TIMEOUT_S:.0f} giây — đã dừng an toàn.",
                                status="timeout")
            return
        if self.pose is None or now - getattr(self, "pose_time", 0.0) > 1.0:
            self.emergency_stop("mất odometry/IMU khi tìm vật")
            return
        with self.lock:
            pts, fresh = self.points.copy(), now - self.points_time < 0.5
        if not fresh:
            self.emergency_stop("mất dữ liệu LiDAR khi tìm vật")
            return

        obj = self._search_target_seen()
        if obj is not None:
            s["seen"] = int(s.get("seen", 0)) + 1
            if s["seen"] >= 2:
                d = obj.get("distance_m")
                b = obj.get("bearing_deg")
                where = ""
                if d is not None:
                    if b is None or abs(float(b)) < 10.0:
                        side = "phía trước"
                    else:
                        side = "bên trái" if float(b) > 0 else "bên phải"
                    where = f" cách khoảng {float(d):.2f} m {side}"
                elif b is not None:
                    if abs(float(b)) < 10.0:
                        where = " phía trước"
                    else:
                        where = " bên trái" if float(b) > 0 else " bên phải"
                self._finish_search(f"Mình thấy {s['name']}{where}. Đã dừng tìm.")
                return
        else:
            s["seen"] = 0

        yaw = self.pose[2]
        if s["phase"] == "scan":
            if s.get("yaw_last") is None:
                s["yaw_last"] = yaw
            delta = math.atan2(math.sin(yaw - s["yaw_last"]), math.cos(yaw - s["yaw_last"]))
            s["swept"] = float(s.get("swept", 0.0)) + abs(delta)
            s["yaw_last"] = yaw
            if s["swept"] >= 2.0 * math.pi - 0.08:
                s.update(phase="creep", creep_start=(self.pose[0], self.pose[1]), creep_t=now)
                self.cmd_pub.publish(Twist())
                return
            why = motion_blocked(Intent("turn", direction="left"), pts, False)
            if why:
                self._finish_search(f"Mình dừng tìm: {why}.", status="stopped")
                return
            cmd = Twist()
            cmd.angular.z = SEARCH_SCAN_WZ
            self.cmd_pub.publish(cmd)
            return

        # creep một đoạn ngắn rồi quét lại
        x0, y0 = s.get("creep_start") or (self.pose[0], self.pose[1])
        moved = math.hypot(self.pose[0] - x0, self.pose[1] - y0)
        if moved >= SEARCH_CREEP_M:
            s.update(phase="scan", yaw_last=yaw, swept=0.0, seen=0)
            self.cmd_pub.publish(Twist())
            return
        probe = Intent("move", direction="forward", distance_m=SEARCH_CREEP_M)
        why = motion_blocked(probe, pts, False, SEARCH_CREEP_SPEED,
                             self._fresh_depth(), self._camera_objects(), s["target"])
        if why:
            self._finish_search(f"Mình dừng tìm vì {why}.", status="stopped")
            return
        cmd = Twist()
        cmd.linear.x = SEARCH_CREEP_SPEED
        self.cmd_pub.publish(cmd)

    def start_motion(self, it: Intent, info: dict) -> None:
        if self.mode == "NAV":
            # ADR-031: đang Nav2 ⇒ không lái thay Nav2; nhờ dashboard gửi goal TƯƠNG ĐỐI (Nav2 + costmap tự tránh vật,
            # MPPI Omni đi ngang/chéo được). Một chủ goal (dashboard) ⇒ không xung đột với goal khác.
            ux, uy = it.unit_vector
            dist = it.distance_m if it.kind == "move" else 0.0
            if not math.isfinite(dist):
                self.reply("Đang chạy Nav2 nên mình cần quãng đường cụ thể (vd. 'tiến 2 mét'); 'đi tới khi gặp vật cản' chỉ dùng "
                           "ở chế độ AI tự do.", status="refused", **info)
                return
            dyaw = 0.0 if it.kind == "move" else math.radians(it.angle_deg) * (1.0 if it.direction == "left" else -1.0)
            self.action_pub.publish(String(data=json.dumps(
                {"type": "relative", "dx": ux * dist, "dy": uy * dist, "dyaw": dyaw,
                 "label": f"AI: {it.direction} {dist * 100:.0f} cm" if it.kind == "move" else f"AI: quay {it.direction} {it.angle_deg:.0f}°"},
                ensure_ascii=False)))
            self.reply("Đang Nav2 — gửi thành goal tương đối cho Nav2 (tự tránh vật cản theo costmap).", status="moving", **info)
            return
        if self.mode != "NL":
            hint = ("Đang chạy Nav2 — tôi chỉ gợi ý, không lái thay Nav2." if self.mode == "NAV"
                    else "Bấm nút AI để chuyển controller sang chế độ AI (NL) rồi nói lại.")
            self.reply(f"Chưa thể di chuyển: controller đang ở {self.mode}. {hint}", status="refused", **info)
            return
        if self.search:
            self.cancel_search("chuyển sang lệnh di chuyển")
        if self.pose is None or time.monotonic() - getattr(self, "pose_time", 0.0) > 1.0:
            self.reply("Chưa có odometry/IMU mới — không di chuyển.", status="refused", **info)
            return
        vx, vy, wz = self.motion_twist(it)
        speed = math.hypot(vx, vy)
        why = self._fused_block(it, speed if it.kind == "move" else None)
        if why:
            self.reply(f"Không di chuyển: {why}.", status="refused", **info)
            return
        duration = (it.distance_m / max(speed, 1e-3) if it.kind == "move" else math.radians(it.angle_deg) / max(abs(wz), 1e-3))
        # ADR-037: không giới hạn quãng ⇒ chỉ chặn bằng thời gian an toàn 10 phút/lệnh.
        self.motion = {"intent": it, "start": self.pose, "t0": time.monotonic(),
                       "deadline": time.monotonic() + min(MAX_RUN_S, duration * 2 + 2), "twist": (vx, vy, wz)}
        if it.kind == "move":
            what = (f"{it.direction} tới khi gặp vật cản" if not math.isfinite(it.distance_m)
                    else f"{it.direction} {it.distance_m:.2f} m" if it.distance_m >= 1.0 else f"{it.direction} {it.distance_m * 100:.0f} cm")
        else:
            what = f"quay {it.direction} {it.angle_deg:.0f}°"
        pace = (f"{speed:.2f} m/s" if it.kind == "move" else f"{math.degrees(abs(wz)):.0f}°/s")
        notes = it.notes + [f"PWM {self.slider_pwm} ⇒ {pace}"]
        self.reply(f"Đang thực hiện: {what}. ({'; '.join(notes)})", status="moving", **info)

    def cancel_motion(self, reason: str) -> None:
        if self.motion:
            self.cmd_pub.publish(Twist())
            self.motion = None
            self.reply(f"Đã huỷ chuyển động: {reason}.", status="stopped")

    def motion_tick(self) -> None:
        if self.search:
            self.search_tick()
            return
        m = self.motion
        if not m:
            return
        it: Intent = m["intent"]
        if self.mode != "NL" or not self.enabled:
            self.cancel_motion("chế độ không còn là AI")
            return
        with self.lock:
            fresh = time.monotonic() - self.points_time < 0.5
        vx, vy, wz = m["twist"]
        if not fresh:
            self.emergency_stop("mất dữ liệu LiDAR")
            return
        why = self._fused_block(it, math.hypot(vx, vy) if it.kind == "move" else None)
        if why:
            # ADR-037: gặp vật cản là cách KẾT THÚC bình thường của lệnh đi tự do ⇒ dừng êm, giữ chế độ AI (không dừng khẩn).
            self.cmd_pub.publish(Twist())
            self.motion = None
            x0, y0, _ = m["start"]
            x, y, _ = self.pose
            self.reply(f"Mình đã dừng: {why}. Đã đi được {math.hypot(x - x0, y - y0):.2f} m.", status="done")
            return
        x0, y0, th0 = m["start"]
        x, y, th = self.pose
        if it.kind == "move":
            done = math.hypot(x - x0, y - y0) >= it.distance_m
        else:
            turned = abs(math.atan2(math.sin(th - th0), math.cos(th - th0)))
            done = turned >= math.radians(it.angle_deg) - math.radians(2)
        if done or time.monotonic() > m["deadline"]:
            self.cmd_pub.publish(Twist())
            self.motion = None
            self.reply("Xong." if done else "Hết thời gian cho phép — đã dừng.", status="done" if done else "timeout")
            return
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz        # theo thanh kéo PWM lúc bắt đầu lệnh (ADR-035)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AiAssistantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
