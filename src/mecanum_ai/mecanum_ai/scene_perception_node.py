"""scene_perception — "phía trước robot là vật gì, cách bao xa" (ADR-027, chỉ trên laptop, mặc định TẮT).

Luồng: snapshot JPEG từ camera_hub (không thêm luồng tới Pi) → YOLO11n ONNX (GPU) → hộp + nhãn COCO →
gán vị trí 3D từ ``/camera/points_3d`` (nếu còn mới) hoặc chấm LiDAR ``/scan/local`` chiếu vào ảnh →
``/scene`` (JSON), ``/scene/markers`` (hộp + chữ trong RViz 3D), ``/scene/status``.

Chỉ QUAN SÁT: không gửi lệnh motor, không đổi tốc độ Nav2 (luật 3, 5). Cờ ``person_near`` để bước sau dùng.
Chạy bằng python của venv ``~/.venvs/mecanum_ai`` (launch/camera_3d.launch.py, ``perception:=true``).
"""
from __future__ import annotations

import json
import os
import threading
import time
from collections import Counter, deque
from pathlib import Path
from urllib.request import urlopen

import cv2
import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from mecanum_robot.camera_lidar_autocal import preferred_calibration_path
from mecanum_robot.camera_lidar_fusion import (load_calibration, load_extrinsic, pair_scan_to_frame,
                                               resolve_calibration_path, scan_to_laser_points)

from .depth_3d_node import fusion_config_path
from .geometry import frame_transforms
from .frame_quality import PreprocessConfig, enhance_low_light, frame_stats, quality_gate
from .scene_geometry import (FilterConfig, TemporalConfirm, decode_yolo, describe, letterbox, lidar_summary_vi, lidar_view, objects_to_obstacle_points,
                             person_near, prefilter_with_reason,
                             project_base_points, size_plausible, summary_vi,
                             to_blob)

BEST_EFFORT_1 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE)
RELIABLE_1 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)
LATCHED_1 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)


def default_config_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("mecanum_ai"), "config", "scene_perception.yaml")
    except Exception:  # noqa: BLE001
        return str(Path(__file__).resolve().parents[1] / "config" / "scene_perception.yaml")


class YoloModel:
    def __init__(self, path: str, size: int, prefer_gpu: bool, cpu_threads: int):
        import onnxruntime as ort
        try:
            ort.preload_dlls()
        except Exception:  # noqa: BLE001
            pass
        so = ort.SessionOptions()
        so.intra_op_num_threads = cpu_threads
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        providers = ["CUDAExecutionProvider", "CPUExecutionProvider"] if prefer_gpu else ["CPUExecutionProvider"]
        self.session = ort.InferenceSession(path, so, providers=providers)
        self.gpu = self.session.get_providers()[0] == "CUDAExecutionProvider"
        inp = self.session.get_inputs()[0]
        self.input = inp.name
        self.fp16 = "float16" in inp.type
        self.size = size

    def __call__(self, bgr: np.ndarray):
        img, ratio, pad = letterbox(bgr, self.size)
        out = self.session.run(None, {self.input: to_blob(img, self.fp16)})[0]
        return out.astype(np.float32), ratio, pad, img


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    """PointCloud2 x,y,z float32 (offset 0/4/8, như depth_3d phát) ⇒ Nx3."""
    if msg.width * msg.height == 0:
        return np.zeros((0, 3), np.float32)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
    return raw[:, :12].copy().view(np.float32).reshape(-1, 3)


class ScenePerceptionNode(Node):
    def __init__(self):
        super().__init__("scene_perception")
        self.declare_parameter("config_file", default_config_path())
        with open(self.get_parameter("config_file").value, encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f) or {}
        c = self.cfg
        self.snapshot_url = os.environ.get("MECANUM_CAMERA_HUB_SNAPSHOT", c["snapshot_url"])
        self.lock = threading.Lock()
        self.scans: deque = deque(maxlen=5)
        self.cloud = (0.0, np.zeros((0, 3), np.float32))   # (monotonic lúc nhận, điểm)
        self.scene_pub = self.create_publisher(String, c["scene_topic"], RELIABLE_1)
        self.marker_pub = self.create_publisher(MarkerArray, c["marker_topic"], RELIABLE_1)
        # ADR-041: vật YOLO (đã có vị trí 3D) ⇒ PointCloud2 cho VoxelLayer của Nav2 — "con mắt" camera báo vật cản phía trước.
        self.obstacle_pub = self.create_publisher(PointCloud2, c.get("obstacle_topic", "/scene/obstacles"), BEST_EFFORT_1)
        self.status_pub = self.create_publisher(String, c["status_topic"], BEST_EFFORT_1)
        self.create_subscription(LaserScan, c["scan_topic"], self.on_scan, BEST_EFFORT_1)
        self.create_subscription(PointCloud2, c["cloud_topic"], self.on_cloud, BEST_EFFORT_1)
        self.create_subscription(Odometry, c.get("odom_topic", "/odom"), self.on_odom, BEST_EFFORT_1)
        # ADR-030: trợ lý AI đang suy nghĩ ⇒ hạ tần số YOLO để nhường GPU cho bonsai.
        self.ai_busy = False
        self.create_subscription(Bool, "/ai/busy", lambda m: setattr(self, "ai_busy", bool(m.data)),
                                 QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # ADR-119: Nav2 ưu tiên control loop; hạ YOLO xuống rate_hz_nav.
        self.nav_active = False
        self.create_subscription(String, "/robot/control_mode", self.on_control_mode, LATCHED_1)
        self.twist = (0.0, 0.0, 0.0)
        self.twist_time = 0.0
        self.pre = PreprocessConfig.from_dict(c.get("preprocess"))
        self.filt = FilterConfig.from_dict(c.get("filter"))
        self.confirm = TemporalConfirm(self.filt.confirm_hits if self.filt.enabled else 1,
                                       self.filt.confirm_window, self.filt.match_iou)
        m = c["model"]
        path = os.path.expanduser(os.environ.get("MECANUM_YOLO_MODEL") or m["path"])   # run_robot.sh --yoloe
        self.model = None
        self.model_error = ""
        if not Path(path).is_file():
            self.model_error = f"thiếu model {path} — chạy scripts/export_yolo_onnx.sh"
            self.get_logger().error(self.model_error)
        else:
            self.model = YoloModel(path, int(m.get("input_size", 640)), bool(m.get("prefer_gpu", True)),
                                   int(m.get("cpu_threads", 4)))
            # ADR-034: YOLOE từ vựng "nướng sẵn" ⇒ <model>.json chứa danh sách lớp; không có ⇒ COCO 80 lớp.
            names_file = Path(path).with_suffix(".json")
            if names_file.is_file():
                from .scene_geometry import set_class_names
                set_class_names(json.loads(names_file.read_text(encoding="utf-8"))["names"])
                self.get_logger().info(f"Lớp tuỳ biến ({names_file.name}): {names_file.read_text(encoding='utf-8')[:200]}")
            self.get_logger().info(f"YOLO {'GPU' if self.model.gpu else 'CPU'} ({path}); snapshot {self.snapshot_url}")
        self._calib_mtime = None
        self.stats = {"frames": 0, "published": 0, "errors": 0}
        self.last_seq = -1
        self.last_ids = 0
        # ADR-037: khung "AI đang thấy gì" — đúng ảnh đầu vào YOLO, HTTP cục bộ 127.0.0.1:8092/yolo (không qua DDS).
        self.preview = None
        pv = c.get("preview", {}) or {}
        if bool(pv.get("enabled", True)):
            try:
                from .yolo_preview import YoloPreview
                self.preview = YoloPreview(port=int(pv.get("port", 8092)))
                self.preview.start()
                self.get_logger().info(f"Khung YOLO cho tab AI: http://127.0.0.1:{self.preview.port}/yolo")
            except OSError as exc:
                self.preview = None
                self.get_logger().warning(f"Không mở được cổng khung YOLO: {exc}")
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()

    # ------------------------------------------------------------ callbacks (chỉ sao chép)
    def on_scan(self, msg: LaserScan):
        snap = {"frame_id": msg.header.frame_id, "stamp_s": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                "angle_min": msg.angle_min, "angle_increment": msg.angle_increment,
                "time_increment": msg.time_increment, "range_min": msg.range_min, "range_max": msg.range_max,
                "ranges": list(msg.ranges)}
        with self.lock:
            self.scans.append(snap)

    def on_odom(self, msg: Odometry):
        t = msg.twist.twist
        self.twist = (t.linear.x, t.linear.y, t.angular.z)
        self.twist_time = time.monotonic()

    def moving(self) -> bool:
        vx, vy, wz = self.twist
        return time.monotonic() - self.twist_time < 1.0 and (abs(wz) > 0.3 or (vx * vx + vy * vy) ** 0.5 > 0.15)

    def on_control_mode(self, msg: String) -> None:
        self.nav_active = msg.data.strip().upper() == "NAV"

    def on_cloud(self, msg: PointCloud2):
        pts = cloud_to_xyz(msg)
        with self.lock:
            self.cloud = (time.monotonic(), pts)

    # ------------------------------------------------------------ calibration (giống depth_3d)
    def load_calibration(self):
        fcfg_path = fusion_config_path()
        with open(fcfg_path, encoding="utf-8") as f:
            fcfg = yaml.safe_load(f) or {}
        cal = fcfg.get("calibration", {})
        intr = preferred_calibration_path(resolve_calibration_path(fcfg_path, cal.get("intrinsics_file"),
                                                                   "camera_intrinsics.yaml"))
        extr = preferred_calibration_path(resolve_calibration_path(fcfg_path, cal.get("extrinsics_file"),
                                                                   "camera_lidar_extrinsics.yaml"))
        mtime = (os.path.getmtime(intr), os.path.getmtime(extr))
        if mtime == self._calib_mtime:
            return
        self.W, self.H, self.K, _D, _ = load_calibration(intr)
        xyz, rpy = load_extrinsic(extr)
        self.T_base_opt, self.T_opt_laser = frame_transforms(xyz, rpy)
        self.T_base_laser = self.T_base_opt @ self.T_opt_laser
        self._calib_mtime = mtime

    # ------------------------------------------------------------ worker
    def loop(self):
        base_rate = float(self.cfg.get("rate_hz", 5.0))
        busy_rate = float(self.cfg.get("rate_hz_ai_busy", 2.0))
        nav_rate = float(self.cfg.get("rate_hz_nav", busy_rate))
        last_status = 0.0
        while not self.stop.is_set() and rclpy.ok():
            rate = busy_rate if self.ai_busy else (nav_rate if self.nav_active else base_rate)
            t0 = time.monotonic()
            info = {}
            try:
                info = self.process_once() if self.model is not None else {"error": self.model_error}
            except Exception as exc:  # noqa: BLE001 — node không chết vì một khung lỗi
                self.stats["errors"] += 1
                info = {"error": str(exc)[:160]}
            if time.monotonic() - last_status > 2.0:
                last_status = time.monotonic()
                self.status_pub.publish(String(data=json.dumps(
                    {"rate_hz": rate, "ai_busy": bool(self.ai_busy), "nav_active": bool(self.nav_active),
                     "gpu": bool(self.model and self.model.gpu), **self.stats, **info},
                    ensure_ascii=False)))
            self.stop.wait(max(0.0, 1.0 / max(rate, 0.1) - (time.monotonic() - t0)) if self.model else 5.0)

    def fetch(self):
        with urlopen(self.snapshot_url, timeout=1.0) as r:
            seq = int(r.headers.get("X-Frame-Seq", "-1"))
            received = float(r.headers.get("X-Frame-Received", "0") or 0)
            return seq, received, r.read()

    def sources(self, received: float):
        """Nguồn điểm 3D theo ưu tiên: cloud camera còn mới, rồi LiDAR ghép theo thời điểm khung."""
        out = []
        with self.lock:
            cloud_t, cloud = self.cloud
            scans = list(self.scans)
        if cloud.shape[0] and time.monotonic() - cloud_t <= float(self.cfg["cloud_max_age_s"]):
            out.append(("cloud", *project_base_points(cloud, self.T_base_opt, self.K, self.W, self.H)))
        scan, _delta = pair_scan_to_frame(received, scans, 0.25, 0.6, time.time())
        if scan is not None:
            laser = scan_to_laser_points(scan)
            base = (self.T_base_laser[:3, :3] @ laser.T).T + self.T_base_laser[:3, 3]
            out.append(("lidar", *project_base_points(base, self.T_base_opt, self.K, self.W, self.H)))
        return out

    def process_once(self) -> dict:
        self.load_calibration()
        seq, received, data = self.fetch()
        if seq == self.last_seq:
            return {"note": "frame trùng"}
        self.last_seq = seq
        self.stats["frames"] += 1
        t0 = time.perf_counter()
        bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError("không giải mã được JPEG")
        if bgr.shape[1] != self.W or bgr.shape[0] != self.H:   # calibration theo kích thước gốc
            bgr = cv2.resize(bgr, (self.W, self.H))
        # 1) Tiền xử lý: thống kê → cổng chất lượng → tăng sáng chỉ khi tối (ảnh thường giữ nguyên).
        stats = frame_stats(bgr)
        quality = {**stats.to_dict(), "enhanced": False}
        bad = quality_gate(stats, self.pre, moving=self.moving())
        srcs = self.sources(received)
        # 2026-11-19: LiDAR trong khung camera cho tab AI + trợ lý — có cả khi YOLO không thấy vật / ảnh bị loại.
        lidar = next(((u, v, p) for name, u, v, p in srcs if name == "lidar"), None)
        lview = lidar_view(*lidar, self.W) if lidar is not None else None
        base = {"stamp": received, "seq": seq, "frame": "base_link", "image_size": [self.W, self.H],
                "image_quality": bad or "tốt", "quality": quality, "lidar": lview, "lidar_summary": lidar_summary_vi(lview)}
        if bad:
            self.confirm.reset()
            self.stats[f"skipped_{'dark' if bad == 'tối' else 'blur'}"] = self.stats.get(
                f"skipped_{'dark' if bad == 'tối' else 'blur'}", 0) + 1
            scene = {**base, "person_near": False, "objects": [], "raw_detections": 0,
                     "prefilter_detections": 0, "confirmed_detections": 0, "certain_objects": 0,
                     "summary": f"Ảnh camera {bad} — không nhận diện được (không có nghĩa là phía trước trống)."}
            if self.preview is not None and self.preview.wanted():
                self.preview.update(letterbox(bgr, self.model.size)[0])   # vẫn hiện ảnh (bị loại) để biết vì sao
            self.scene_pub.publish(String(data=json.dumps(scene, ensure_ascii=False)))
            self.publish_markers([])
            self.publish_obstacles([], received)
            return {"skipped": bad, "objects": 0, "raw_detections": 0,
                    "prefilter_detections": 0, "confirmed_detections": 0, "certain_objects": 0,
                    "filter_reasons": {}, "best_raw": [], **quality}
        bgr, quality["enhanced"] = enhance_low_light(bgr, stats, self.pre)
        if quality["enhanced"]:
            base["image_quality"] = "tối (đã tăng sáng)"
        t_pre = time.perf_counter()
        out, ratio, pad, lb = self.model(bgr)
        t_model = time.perf_counter()
        if self.preview is not None:
            self.preview.update(lb)                                    # ĐÚNG ảnh YOLO nhận (sau tăng sáng + letterbox)
        # 2) YOLO + lọc sau: lớp trong nhà, ngưỡng theo lớp, hộp đủ lớn, xác nhận nhiều khung, kích thước 3D hợp lý.
        det_cfg = self.cfg["detect"]
        raw = decode_yolo(out, ratio, pad, self.W, self.H, float(det_cfg["conf"]), float(det_cfg["iou"]),
                          det_cfg.get("classes"), int(det_cfg.get("max_det", 30)))
        # ADR-111: giữ lý do từng detection bị lọc để /scene/status giải thích
        # “raw>0 nhưng objects=0” thay vì để AI đoán.
        choices = prefilter_with_reason(raw, self.filt)
        prefiltered = [det for det, reason in choices if reason is None]
        reason_by_id = {id(det): reason for det, reason in choices}
        confirmed, confirm_debug = self.confirm.update_with_debug(prefiltered)
        objects = describe(confirmed, srcs, self.K, self.T_base_opt)
        for o in objects:
            # ADR-099: top-2 sát nhau (person ~ chair) thì không khẳng định;
            # vẫn hiển thị để người dùng biết, nhưng không kích hoạt person_near.
            o.certain = bool(size_plausible(o, self.filt) and not o.ambiguous)
        near = person_near(objects, float(self.cfg["person_near_m"]),
                           min_score=float(self.filt.obstacle_min_score))
        reason_counts = Counter(reason for _det, reason in choices if reason)
        filter_reasons = {key: int(reason_counts.get(key, 0))
                          for key in ("outdoor_class", "low_score", "tiny_box")}
        filter_reasons["not_confirmed"] = max(0, len(prefiltered) - len(confirmed))
        best_raw = []
        for det in sorted(raw, key=lambda x: float(x.score), reverse=True)[:5]:
            reason = reason_by_id.get(id(det), "not_confirmed")
            best_raw.append({"label": det.label, "score": round(float(det.score), 3),
                             "box_px": [int(round(det.x1)), int(round(det.y1)),
                                        int(round(det.x2)), int(round(det.y2))],
                             "accepted": reason is None, "reason": reason or "accepted"})
        stage = {"raw_detections": len(raw), "prefilter_detections": len(prefiltered),
                 "confirmed_detections": len(confirmed), "certain_objects": sum(bool(o.certain) for o in objects)}
        scene = {**base, "person_near": near, "summary": summary_vi(objects),
                 "yolo_input": [self.model.size, ratio, list(pad)],
                 "objects": [o.to_dict() for o in objects], **stage,
                 "filter_reasons": filter_reasons, "best_raw": best_raw}
        self.scene_pub.publish(String(data=json.dumps(scene, ensure_ascii=False)))
        self.publish_markers(objects)
        self.publish_obstacles(objects, received)
        self.stats["published"] += 1
        return {"objects": len(objects), "person_near": near, **stage, **quality,
                "filter_reasons": filter_reasons, "best_raw": best_raw,
                "pending_confirmation": confirm_debug,
                "pre_ms": round((t_pre - t0) * 1000, 1), "model_ms": round((t_model - t_pre) * 1000, 1),
                "total_ms": round((time.perf_counter() - t0) * 1000, 1),
                "frame_age_s": round(time.time() - received, 3)}

    def publish_obstacles(self, objects, stamp_wall_s: float) -> None:
        """Điểm vật cản YOLO (base_link) — luôn phát kể cả rỗng để costmap biết camera vẫn sống."""
        pts = objects_to_obstacle_points(objects, min_score=float(self.filt.obstacle_min_score))
        msg = PointCloud2()
        msg.header.frame_id = "base_link"
        stamp = stamp_wall_s or time.time()
        sec = int(stamp)
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, int((stamp - sec) * 1e9)
        msg.height, msg.width = 1, int(pts.shape[0])
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        msg.is_bigendian, msg.is_dense, msg.point_step = False, True, 12
        msg.row_step = 12 * msg.width
        msg.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
        self.obstacle_pub.publish(msg)
        self.stats["obstacle_points"] = int(pts.shape[0])

    def publish_markers(self, objects):
        markers = [Marker(action=Marker.DELETEALL)]
        life = Duration(sec=1, nanosec=0)
        for i, o in enumerate(o for o in objects if o.distance_m is not None):
            color = (1.0, 0.25, 0.2) if o.label == "person" else (1.0, 0.75, 0.1)
            box = Marker(type=Marker.CUBE, ns="scene_box", id=i, lifetime=life)
            box.header.frame_id = "base_link"
            w = max(0.08, o.width_m or 0.1)
            h = max(0.08, o.height_m or 0.1)
            box.pose.position.x = o.distance_m + 0.05
            box.pose.position.y = o.y_m
            box.pose.position.z = h / 2
            box.pose.orientation.w = 1.0
            box.scale.x, box.scale.y, box.scale.z = 0.1, w, h
            box.color.r, box.color.g, box.color.b, box.color.a = (*color, 0.45)
            text = Marker(type=Marker.TEXT_VIEW_FACING, ns="scene_label", id=i, lifetime=life)
            text.header.frame_id = "base_link"
            text.pose.position.x, text.pose.position.y, text.pose.position.z = box.pose.position.x, o.y_m, h + 0.12
            text.pose.orientation.w = 1.0
            text.scale.z = 0.09
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = f"{o.label_vi} {o.distance_m:.2f} m"
            markers += [box, text]
        self.marker_pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = ScenePerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop.set()
        node.worker.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
