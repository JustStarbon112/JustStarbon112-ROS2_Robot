"""depth_3d_node — camera + LiDAR 2D → đám mây điểm 3D thưa (chỉ trên laptop).

Luồng: snapshot JPEG từ camera_hub (localhost, không thêm luồng tới Pi) → giải mã nửa độ phân giải
→ Depth Anything V2-Small (ONNX, GPU) → quy ra mét bằng điểm LiDAR ``/scan/local`` (+ mặt sàn)
→ ``/camera/points_3d`` (PointCloud2, frame base_link) cho Nav2 VoxelLayer và octomap.

Tối ưu tải: chạy ``rate_moving_hz`` khi robot chạy, ``rate_idle_hz`` khi đứng yên, bỏ khung khi
quay nhanh; queue depth 1; không ghép được LiDAR ⇒ KHÔNG publish (không đoán).
Chạy bằng python của venv ``~/.venvs/mecanum_ai`` (xem launch/camera_3d.launch.py).
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path
from urllib.request import urlopen

import cv2
import numpy as np
import rclpy
import tf2_ros
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import String

from mecanum_robot.camera_lidar_autocal import preferred_calibration_path
from mecanum_robot.camera_lidar_fusion import (load_calibration, load_extrinsic, pair_scan_to_frame,
                                               resolve_calibration_path, scan_to_laser_points)
from mecanum_robot.imu_fusion import level_points_base, quat_is_valid, quat_roll_pitch_deg, quat_to_matrix

from .cloud_builder import build_cloud
from .depth_scale import (MetricScaleFit, RowGain, ScaleEma, apply_range_offset, fit_frame, fit_metric_scale,
                          lidar_anchors, sample_map)
from .geometry import frame_transforms

BEST_EFFORT_1 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                           reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE)
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def default_config_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("mecanum_ai"), "config", "depth_3d.yaml")
    except Exception:  # noqa: BLE001 — chạy từ source
        return str(Path(__file__).resolve().parents[1] / "config" / "depth_3d.yaml")


def fusion_config_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("mecanum_robot"), "config", "camera_lidar_fusion.yaml")
    except Exception:  # noqa: BLE001
        return str(Path(__file__).resolve().parents[2] / "mecanum_robot" / "config" / "camera_lidar_fusion.yaml")


class DepthModel:
    def __init__(self, path: str, input_w: int, input_h: int, prefer_gpu: bool, cpu_threads: int):
        import onnxruntime as ort
        try:
            ort.preload_dlls()  # thư viện CUDA/cuDNN cài qua pip trong venv
        except Exception:  # noqa: BLE001
            pass
        so = ort.SessionOptions()
        so.intra_op_num_threads = cpu_threads
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        providers = (["CUDAExecutionProvider", "CPUExecutionProvider"] if prefer_gpu
                     else ["CPUExecutionProvider"])
        self.session = ort.InferenceSession(os.path.expanduser(path), so, providers=providers)
        self.gpu = self.session.get_providers()[0] == "CUDAExecutionProvider"
        self.input = self.session.get_inputs()[0].name
        self.w, self.h = input_w, input_h

    def __call__(self, bgr_small: np.ndarray) -> np.ndarray:
        rgb = cv2.cvtColor(cv2.resize(bgr_small, (self.w, self.h), interpolation=cv2.INTER_AREA),
                           cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        x = ((rgb - MEAN) / STD).transpose(2, 0, 1)[None]
        return self.session.run(None, {self.input: x})[0][0].astype(np.float32)


def any_octomap_subscriber(node_names) -> bool:
    """Có node octomap_server (đang tạo map 3D) trong danh sách subscriber của cloud không."""
    return any(str(n).startswith("octomap") for n in node_names)


class Depth3DNode(Node):
    def __init__(self):
        super().__init__("depth_3d")
        self.declare_parameter("config_file", default_config_path())
        with open(self.get_parameter("config_file").value, encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f) or {}
        c = self.cfg
        self.snapshot_url = os.environ.get("MECANUM_CAMERA_HUB_SNAPSHOT", c["snapshot_url"])
        self.scans: deque = deque(maxlen=5)
        self.twist = (0.0, 0.0, 0.0)
        self.twist_time = 0.0
        self._mapping_cache = (0.0, False)   # (monotonic lúc kiểm tra, octomap có nghe cloud không)
        self.lock = threading.Lock()
        self.pub = self.create_publisher(PointCloud2, c["cloud_topic"], BEST_EFFORT_1)
        self.status_pub = self.create_publisher(String, c["status_topic"], BEST_EFFORT_1)
        self.create_subscription(LaserScan, c["scan_topic"], self.on_scan, BEST_EFFORT_1)
        self.create_subscription(Odometry, c["odom_topic"], self.on_odom, BEST_EFFORT_1)
        # ADR-058: level cloud camera bằng roll/pitch Madgwick. Mặc định TẮT.
        # Không đổi calibration camera–LiDAR, không đổi frame/topic.
        lv = c.get("leveling", {}) or {}
        self.leveling_enabled = bool(lv.get("enabled", False))
        self.leveling_max_imu_age_s = float(lv.get("max_imu_age_s", 0.20))
        self.leveling_max_roll_pitch_deg = float(lv.get("max_roll_pitch_deg", 20.0))
        self.latest_imu: Imu | None = None
        self.latest_imu_time = 0.0
        self.imu_lock = threading.Lock()
        self.tf_buffer = None
        self.tf_listener = None
        self.R_base_imu: np.ndarray | None = None
        self.imu_tf_warned = False
        self.last_level_info = {
            "leveled": False,
            "level_reason": "waiting" if self.leveling_enabled else "disabled",
            "level_roll_deg": 0.0,
            "level_pitch_deg": 0.0,
        }
        if self.leveling_enabled:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.create_subscription(
                Imu, str(c.get("imu_topic", "/imu/data")), self.on_imu, BEST_EFFORT_1
            )
            self.get_logger().info("ADR-058: level cloud camera bằng IMU (mặc định thử roll/pitch)")
        m = c["model"]
        # ADR-033: "metric" = Depth Anything V2 Metric-Indoor (độ sâu mét) ⇒ LiDAR chỉ sửa 1 hệ số thang + EMA;
        # "relative" (mặc định) = cách cũ (fit 1/Z = a·d + b mỗi khung).
        self.kind = str(os.environ.get("MECANUM_DEPTH_KIND") or m.get("kind", "relative")).lower()   # run_robot.sh --metric-depth
        path = m.get("metric_path") if self.kind == "metric" else m["path"]
        if self.kind == "metric" and not Path(os.path.expanduser(str(path))).is_file():
            self.get_logger().error(f"Thiếu model metric {path} (scripts/export_depth_metric.sh) — dùng model tương đối.")
            self.kind, path = "relative", m["path"]
        self.model = DepthModel(path, int(m["input_width"]), int(m["input_height"]),
                                bool(m.get("prefer_gpu", True)), int(m.get("cpu_threads", 4)))
        mc = c.get("metric", {}) or {}
        self.scale_ema = ScaleEma(float(mc.get("ema_alpha", 0.3)), float(mc.get("max_jump", 0.15)),
                                  float(mc.get("max_age_s", 300.0)))
        self.get_logger().info(f"Depth model {'GPU' if self.model.gpu else 'CPU'}; snapshot {self.snapshot_url}")
        self._calib_mtime = None
        self.load_calibration()
        self.row_gain = None
        self._row_gain_mtime = None
        self.load_row_gain()
        self.stats = {"frames": 0, "published": 0, "skipped_motion": 0, "no_scan": 0, "no_fit": 0,
                      "errors": 0}
        self.last_seq = -1
        self.last_fit = None            # khung tốt gần nhất — dùng khi cảnh "phẳng"
        self.last_fit_time = 0.0
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()

    # ------------------------------------------------------------ callbacks (chỉ sao chép)
    def on_scan(self, msg: LaserScan):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        snap = {"frame_id": msg.header.frame_id, "stamp_s": stamp, "angle_min": msg.angle_min,
                "angle_increment": msg.angle_increment, "time_increment": msg.time_increment,
                "range_min": msg.range_min, "range_max": msg.range_max, "ranges": list(msg.ranges)}
        with self.lock:
            self.scans.append(snap)

    def on_odom(self, msg: Odometry):
        t = msg.twist.twist
        self.twist = (t.linear.x, t.linear.y, t.angular.z)
        self.twist_time = time.monotonic()

    def on_imu(self, msg: Imu):
        # Chỉ giữ mẫu mới nhất; worker thread đọc bản copy dưới lock.
        with self.imu_lock:
            self.latest_imu = msg
            self.latest_imu_time = time.monotonic()

    # ------------------------------------------------------------ calibration (tự nạp lại khi file đổi)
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
        self.W, self.H, self.K, self.D, _ = load_calibration(intr)
        xyz, rpy = load_extrinsic(extr)
        self.T_base_opt, self.T_opt_laser = frame_transforms(xyz, rpy)
        self._calib_mtime = mtime
        self.get_logger().info(f"Calibration: {intr} | {extr} xyz={list(xyz)} rpy={list(rpy)}")

    def load_row_gain(self):
        """Bảng bù lệch theo hàng ảnh (ADR-020), tự nạp lại khi file đổi; không có file ⇒ không bù."""
        path = Path(os.path.expanduser(self.cfg.get("row_gain_file", "~/.config/mecanum_robot/depth_row_gain.yaml")))
        mtime = path.stat().st_mtime if path.is_file() else None
        if mtime == self._row_gain_mtime:
            return
        self._row_gain_mtime = mtime
        self.row_gain = None
        if mtime is not None:
            with path.open(encoding="utf-8") as f:
                self.row_gain = RowGain.from_dict(yaml.safe_load(f) or {})
            self.get_logger().info(f"Row gain: {path} ({'OK' if self.row_gain else 'không hợp lệ — bỏ qua'})")

    # ------------------------------------------------------------ worker
    def current_rate(self) -> tuple[float, bool]:
        c = self.cfg["rates"]
        vx, vy, wz = self.twist
        fresh = time.monotonic() - self.twist_time < 1.0
        if fresh and abs(wz) > float(c["skip_if_abs_wz_above"]):
            return float(c["moving_hz"]), True
        moving = fresh and (math.hypot(vx, vy) > 0.02 or abs(wz) > 0.05)
        mapping = os.environ.get("MECANUM_CAMERA_3D_MAPPING", "0") == "1" or self.octomap_active()
        return float(c["moving_hz"] if (moving or mapping) else c["idle_hz"]), False

    def octomap_active(self) -> bool:
        """True khi octomap_server đang subscribe cloud (dashboard bấm SLAM) — kiểm tra tối đa 2 s/lần."""
        checked, active = self._mapping_cache
        now = time.monotonic()
        if now - checked < 2.0:
            return active
        try:
            infos = self.get_subscriptions_info_by_topic(self.cfg["cloud_topic"])
            active = any_octomap_subscriber(i.node_name for i in infos)
        except Exception:  # noqa: BLE001 — truy vấn graph lỗi thì giữ giá trị cũ
            pass
        self._mapping_cache = (now, active)
        return active

    def fetch(self):
        with urlopen(self.snapshot_url, timeout=1.0) as r:
            seq = int(r.headers.get("X-Frame-Seq", "-1"))
            received = float(r.headers.get("X-Frame-Received", "0") or 0)
            data = r.read()
        return seq, received, data

    def loop(self):
        status_every = 2.0
        last_status = 0.0
        while not self.stop.is_set() and rclpy.ok():
            t0 = time.monotonic()
            rate, skip = self.current_rate()
            info = {}
            try:
                if skip:
                    self.stats["skipped_motion"] += 1
                else:
                    info = self.process_once()
            except Exception as exc:  # noqa: BLE001 — node không được chết vì 1 khung lỗi
                self.stats["errors"] += 1
                info = {"error": str(exc)[:160]}
            now = time.monotonic()
            if now - last_status > status_every:
                last_status = now
                msg = String()
                msg.data = json.dumps(
                    {
                        "rate_hz": rate,
                        "gpu": self.model.gpu,
                        **self.stats,
                        **info,
                        **self.last_level_info,
                    }
                )
                self.status_pub.publish(msg)
            self.stop.wait(max(0.0, 1.0 / max(rate, 0.05) - (time.monotonic() - t0)))

    def process_once(self) -> dict:
        self.load_calibration()
        self.load_row_gain()
        seq, received, data = self.fetch()
        if seq == self.last_seq:
            return {"note": "frame trùng"}
        self.last_seq = seq
        self.stats["frames"] += 1
        t_start = time.perf_counter()
        small = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if small is None:
            raise ValueError("không giải mã được JPEG")
        if abs(small.shape[1] * 2 - self.W) > 2 or abs(small.shape[0] * 2 - self.H) > 2:
            raise ValueError(f"ảnh {small.shape[1]*2}x{small.shape[0]*2} khác calibration {self.W}x{self.H}")
        pc = self.cfg["pairing"]
        with self.lock:
            scans = list(self.scans)
        scan, delta = pair_scan_to_frame(received, scans, float(pc["max_pair_diff_s"]),
                                         float(pc["max_scan_age_s"]), time.time())
        if scan is None:
            self.stats["no_scan"] += 1
            return {"note": "không ghép được scan", "pair_delta_s": delta}
        depth = self.model(small)
        t_model = time.perf_counter()
        if self.kind == "metric":
            return self._process_metric(depth, scan, small, received, delta, t_start, t_model)
        laser_pts = apply_range_offset(scan_to_laser_points(scan),
                                       float(self.cfg.get("lidar_range_offset_m", 0.0)))
        u, v, z = lidar_anchors(laser_pts, self.T_opt_laser, self.K, self.W, self.H)
        fc = self.cfg["fit"]
        fit = fit_frame(depth, u, v, z, self.K, self.T_base_opt, self.W, self.H,
                        use_floor=bool(fc["use_floor"]), min_points=int(fc["min_lidar_points"]),
                        inlier_tol_rel=float(fc["inlier_tol_rel"]), min_spread=float(fc["min_spread"]),
                        prior=self.last_fit if time.monotonic() - self.last_fit_time < float(fc["prior_max_age_s"]) else None)
        if fit is None or fit.rms_rel > float(fc["max_rms_rel"]):
            self.stats["no_fit"] += 1
            return {"note": "fit thất bại", "anchors": int(u.size),
                    "rms_rel": None if fit is None else round(fit.rms_rel, 3)}
        if fit.inliers >= int(fc["min_lidar_points"]) and fit.a != getattr(self.last_fit, "a", None):
            self.last_fit, self.last_fit_time = fit, time.monotonic()   # chỉ fit 2 tham số thật làm prior
        pts = self._cloud(depth, fit, small, received)
        self.stats["published"] += 1
        return {"points": int(pts.shape[0]), "anchors": int(u.size), "inliers": fit.inliers,
                "rms_rel": round(fit.rms_rel, 3), "scale_a": round(fit.a, 4), "row_gain": self.row_gain is not None, "pair_delta_s": round(delta, 3),
                "model_ms": round((t_model - t_start) * 1000, 1),
                "total_ms": round((time.perf_counter() - t_start) * 1000, 1),
                "frame_age_s": round(time.time() - received, 3)}

    def _level_cloud(self, pts: np.ndarray, received: float) -> tuple[np.ndarray, dict]:
        """ADR-058: bỏ roll/pitch khỏi cloud; lỗi/thiếu IMU ⇒ trả cloud gốc."""
        info = {
            "leveled": False,
            "level_reason": "disabled" if not self.leveling_enabled else "waiting",
            "level_roll_deg": 0.0,
            "level_pitch_deg": 0.0,
        }
        if not self.leveling_enabled or pts.size == 0:
            return pts, info
        with self.imu_lock:
            imu = self.latest_imu
            imu_time = self.latest_imu_time
        if imu is None:
            info["level_reason"] = "no_imu"
            return pts, info
        age = time.monotonic() - imu_time
        info["imu_age_s"] = round(age, 3)
        if age > self.leveling_max_imu_age_s:
            info["level_reason"] = "imu_stale"
            return pts, info
        o = imu.orientation
        if imu.orientation_covariance[0] < 0.0:
            info["level_reason"] = "no_orientation"
            return pts, info
        if not quat_is_valid(o.x, o.y, o.z, o.w):
            info["level_reason"] = "invalid_quaternion"
            return pts, info
        roll_deg, pitch_deg = quat_roll_pitch_deg(o.x, o.y, o.z, o.w)
        info["level_roll_deg"] = round(roll_deg, 2)
        info["level_pitch_deg"] = round(pitch_deg, 2)
        if max(abs(roll_deg), abs(pitch_deg)) > self.leveling_max_roll_pitch_deg:
            info["level_reason"] = "tilt_too_large"
            return pts, info
        if self.R_base_imu is None:
            if self.tf_buffer is None:
                info["level_reason"] = "no_tf_buffer"
                return pts, info
            try:
                tf = self.tf_buffer.lookup_transform("base_link", "imu_link", Time())
                q = tf.transform.rotation
                self.R_base_imu = quat_to_matrix(q.x, q.y, q.z, q.w)
            except Exception as exc:  # noqa: BLE001 — thiếu TF thì bỏ level, không chết node
                if not self.imu_tf_warned:
                    self.imu_tf_warned = True
                    self.get_logger().warning(f"ADR-058: thiếu TF base_link←imu_link, bỏ level: {exc}")
                info["level_reason"] = "no_tf"
                return pts, info
        leveled = level_points_base(pts, (o.x, o.y, o.z, o.w), self.R_base_imu)
        if leveled.shape != pts.shape or not np.all(np.isfinite(leveled)):
            info["level_reason"] = "level_failed"
            return pts, info
        info["leveled"] = True
        info["level_reason"] = "ok"
        return leveled, info

    def _cloud(self, depth, fit, small, received) -> np.ndarray:
        cc = self.cfg["cloud"]
        out = build_cloud(depth, fit, self.K, self.T_base_opt, self.W, self.H,
                          step_px=int(cc["step_px"]), min_range_m=float(cc["min_range_m"]),
                          max_range_m=float(cc["max_range_m"]), min_height_m=float(cc["min_height_m"]),
                          max_height_m=float(cc["max_height_m"]), voxel_m=float(cc["voxel_m"]),
                          row_gain=self.row_gain, edge_rel_thresh=float(cc.get("edge_rel_thresh", 0.0)),
                          image_bgr=small if cc.get("rgb", False) else None)
        pts, rgb = out if isinstance(out, tuple) else (out, None)
        pts, self.last_level_info = self._level_cloud(np.asarray(pts, dtype=np.float64), received)
        self.publish_cloud(pts, received, rgb)
        return pts

    def _process_metric(self, depth, scan, small, received, delta, t_start, t_model) -> dict:
        """ADR-033: độ sâu mét từ model ⇒ hệ số thang từ LiDAR (trung vị, loại ngoại lai) ⇒ EMA; không có neo ⇒ thang EMA gần nhất."""
        laser_pts = apply_range_offset(scan_to_laser_points(scan), float(self.cfg.get("lidar_range_offset_m", 0.0)))
        u, v, z = lidar_anchors(laser_pts, self.T_opt_laser, self.K, self.W, self.H)
        fc = self.cfg["fit"]
        mfit = fit_metric_scale(sample_map(depth, u, v, self.W, self.H, window=1), z,
                                min_points=max(4, int(fc["min_lidar_points"]) // 2),
                                inlier_tol_rel=float(fc["inlier_tol_rel"]))
        s = self.scale_ema.update(mfit, time.monotonic())
        if s is None:
            self.stats["no_fit"] += 1
            return {"note": "chưa có thang (cần vài điểm LiDAR trong ảnh)", "anchors": int(u.size)}
        fit = MetricScaleFit(s, mfit.rms_rel if mfit else float("nan"), mfit.inliers if mfit else 0, int(u.size))
        pts = self._cloud(depth, fit, small, received)
        self.stats["published"] += 1
        return {"points": int(pts.shape[0]), "model": "metric", "scale": round(s, 4), "anchors": int(u.size),
                "inliers": fit.inliers, "rms_rel": None if mfit is None else round(mfit.rms_rel, 3),
                "scale_from": "lidar" if mfit else "ema", "pair_delta_s": round(delta, 3),
                "model_ms": round((t_model - t_start) * 1000, 1),
                "total_ms": round((time.perf_counter() - t_start) * 1000, 1)}

    def publish_cloud(self, pts: np.ndarray, stamp_wall_s: float, rgb: np.ndarray | None = None):
        msg = PointCloud2()
        msg.header.frame_id = self.cfg["frame_id"]
        sec = int(stamp_wall_s)
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, int((stamp_wall_s - sec) * 1e9)
        msg.height, msg.width = 1, int(pts.shape[0])
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate("xyz")]
        msg.is_bigendian = False
        msg.is_dense = True
        if rgb is None:
            msg.point_step = 12
            msg.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
        else:   # ADR-033: trường "rgb" kiểu PCL (float32 chứa 0x00RRGGBB) — RViz tô màu ảnh thật
            msg.fields.append(PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1))
            msg.point_step = 16
            packed = (rgb[:, 0].astype(np.uint32) << 16) | (rgb[:, 1].astype(np.uint32) << 8) | rgb[:, 2].astype(np.uint32)
            buf = np.empty((len(pts), 4), dtype=np.float32)
            buf[:, :3] = pts
            buf[:, 3] = packed.view(np.float32)
            msg.data = buf.tobytes()
        msg.row_step = msg.point_step * msg.width
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Depth3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Dừng luồng xử lý trước, rồi mới huỷ node; Ctrl+C có thể đã đóng context rclpy.
        node.stop.set()
        node.worker.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001 — context đã shutdown bởi SIGINT
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
