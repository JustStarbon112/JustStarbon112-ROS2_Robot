"""Laptop command/avoidance controller and raw encoder-odometry source.

Fused state estimation and the odom -> base_footprint transform are owned by
robot_localization.  This node converts the four wheel encoders into a raw
wheel-only odometry: per-wheel angular rate (rad/s), the body twist, and the
integrated relative pose, published together on ``/odom_raw``.
robot_localization fuses vx/vy and yaw-rate twist from that message; the pose
here is the standalone wheel odometry kept for reference and debugging.
"""

import copy
import json
import math
import os
import random
import struct
import sys
import time
from collections import deque
from pathlib import Path as FilePath
from typing import Dict, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.msg import SpeedLimit
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2, PointField, Range
from std_msgs.msg import Bool, ColorRGBA, Float32, Float32MultiArray, Int32, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .config import VehicleConfig
from .costmap_palette import costmap_cloud_payload, costmap_cost_rgb, costmap_render_mode
from .encoder_store import (
    DEFAULT_ENCODER_CPR,
    delete_encoder_cpr,
    encoder_calibration_path,
    load_encoder_cpr,
    save_encoder_cpr,
    validate_encoder_cpr,
)
from .control_logic import (
    MANUAL_ENVELOPE_MODES,
    TWIST_STREAM_MODES,
    mcu_mode_for,
    normalize_control_mode,
    nav_command_is_noise,
    ScanLatencyGate,
    nav_low_speed_boost_factor,
    nav_speed_percent,
    link_speed_factor,
    LINK_EVENT_WINDOW_S,
    manual_speed_capped_twist,
    MANUAL_BREAKAWAY_PWM_FLOOR,
    LINK_FRESH_TIMEOUT_S,
    MANUAL_PWM_MIN,
    MANUAL_PWM_MAX,
    PWM_MIN,
    clamp_pwm,
    pwm_fraction,
    pwm_speed_mps,
    align_scan_to_robot_frame,
    apply_open_loop_floor_deadband,
    slam_teleop_smooth_factor,
    direction_is_blocked,
    filter_laser_scan,
    KalmanRangeFilter,
    laser_scan_duration_s,
    subtract_duration_from_stamp,
    fuse_clearances_cm,
    laser_sector_clearances_cm,
    predictive_stop_distance_cm,
)
from .drive_correction import HeadingHold, WheelTrimLearner
from .encoder_timing import encoder_sample_interval
from .imu_fusion import deskew_scan_ranges
from .kinematics import (
    angle_pwm_to_twist,
    body_to_wheel_rpm,
    wheel_mps_to_body,
)
from .motor_polarity_store import (
    DEFAULT_MOTOR_POLARITY,
    load_motor_polarity,
    motor_polarity_path,
    save_motor_polarity,
    validate_motor_polarity,
)
from .motion_validator import MotionAssessment, MotionValidator
from .wheel_pid_store import (
    load_wheel_pid,
    save_wheel_pid,
    validate_wheel_pid,
    wheel_pid_path,
)
from .protocol import ProtocolError, csv_command, parse_json_line, require_vector
from .qos import (
    COMMAND_QOS, ENCODER_QOS, LATEST_SCAN_QOS, MAP_SNAPSHOT_QOS, MAP_VISUAL_QOS,
    SENSOR_QOS, STATE_QOS,
)
from .wheel_trim_store import (
    load_wheel_trim,
    save_wheel_trim,
    validate_wheel_trim,
    wheel_trim_path,
)



# ADR-047: khung encoder ESP32 về theo cụm qua Wi-Fi; depth 1 làm controller bỏ khung (18 Hz tới ⇒ /odom_raw 13.7 Hz).
ENCODER_SUB_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)

# ADR-050: lái tay + PID mà encoder ESP32 không về quá ngưỡng này ⇒ giữ lệnh 0 (Wi-Fi nghẽn).
ENCODER_STALL_HOLD_S = 0.30

# ADR-084 (opt-in): bắt đầu giảm twist trước ngưỡng dừng cứng để không nhảy 100 % → 0.
# Vẫn dừng hẳn tại ENCODER_STALL_HOLD_S; không kéo dài thời gian chạy mù.
SLAM_TELEOP_SMOOTH_START_S = 0.15
SLAM_TELEOP_SMOOTH_TOPIC = "/robot/slam_teleop_smoothing"


class LaptopController(Node):
    SENSOR_NAMES = ("front", "left", "right", "rear")
    # The ultrasonic stations have no TF frame of their own any more (their
    # tier-2 frames were removed to keep the tree readable), so the Range
    # messages are stamped with the chassis frame.
    SENSOR_FRAMES = ("base_link", "base_link", "base_link", "base_link")

    def __init__(self):
        # ADR-012 + đo 2026-11-21: với Discovery Server, node rclpy có parameter
        # services (mặc định) KHÔNG khớp publisher Pi (0 mẫu/6 s). Controller
        # tiêu thụ trực tiếp /robot/bridge/*, /robot/hardware/status và scan
        # từ Pi ⇒ phải tắt service. Các parameter vẫn đọc được từ launch override.
        super().__init__("robot_controller", start_parameter_services=False)
        # Node này có ~25 subscription; nếu tạo ngay sau init thì Discovery
        # Server chưa kịp đăng ký participant ⇒ mất endpoint (đo 0 mẫu/6 s với
        # 3 subscription khi không pre-spin, 88 mẫu khi có).
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        for name, default in (
            ("mass_kg", 4.6), ("wheel_diameter_m", 0.080),
            ("chassis_length_m", 0.360), ("chassis_width_m", 0.260),
            ("wheelbase_m", 0.237958), ("track_width_m", 0.209557),
            ("encoder_ppr_motor", 11.0), ("gear_ratio", 103.0),
            ("max_motor_rpm", 60.0),
        ):
            self.declare_parameter(name, default)
        cpr_defaults = dict(zip(("fl", "fr", "rl", "rr"), DEFAULT_ENCODER_CPR))
        for wheel in ("fl", "fr", "rl", "rr"):
            self.declare_parameter(f"encoder_cpr_{wheel}", cpr_defaults[wheel])
        self.declare_parameter("lidar_yaw_offset_deg", 180.0)
        self.declare_parameter("slam_pose_max_xy_variance", 0.25)
        self.declare_parameter("slam_path_min_step_m", 0.02)
        self.declare_parameter("slam_path_max_speed_mps", 1.5)
        # Motion validator / odometry gate: wheels spinning without ground
        # contact must not advance the map pose.  See motion_validator.py.
        self.declare_parameter("motion_guard_enabled", True)
        # Apply wheel-spin detection in autonomous mode too, so encoder motion
        # cannot drag the EKF pose forward while the chassis is blocked.
        self.declare_parameter("motion_guard_manual_only", False)
        self.declare_parameter("motion_guard_speed_mps", 0.05)
        self.declare_parameter("motion_guard_yaw_rate_rad_s", 0.08)
        self.declare_parameter("motion_guard_accel_mps2", 0.18)
        self.declare_parameter("motion_guard_gyro_rad_s", 0.06)
        self.declare_parameter("motion_guard_debounce_s", 0.6)
        self.declare_parameter("motion_guard_imu_timeout_s", 0.5)
        # Heading hold: IMU-yaw feedback that keeps translations (straight,
        # strafe, diagonal) from curving when the wheels track at slightly  # different speeds.  See drive_correction.HeadingHold.
        self.declare_parameter("heading_hold_enabled", True)
        self.declare_parameter("encoder_sample_period_s", 0.0642)
        self.declare_parameter("encoder_fresh_timeout_s", 0.75)
        # These signs were repeatedly confirmed by live wheel telemetry on
        # this robot. Loading them at startup lets Nav2 use the closed-loop
        # wheel controller immediately instead of needing a fast calibration
        # drive before obstacle avoidance can command low speeds.
        # ESP32 applies ENCDIR before publishing RPM/counts; downstream signs
        # must be identity to avoid applying FL/RL polarity a second time.
        self.declare_parameter("encoder_polarity", [1, 1, 1, 1])
        self.declare_parameter("imu_gyro_yaw_variance_floor", 0.0004)
        self.declare_parameter("encoder_yaw_rate_variance", 0.0016)
        self.declare_parameter("scan_speckle_distance_m", 0.30)
        # ADR-150: scans held back by the tunnel must not be restamped as fresh.
        self.declare_parameter("scan_max_extra_latency_s", 0.35)
        self.declare_parameter("scan_latency_window_s", 30.0)
        self.declare_parameter("scan_kalman_enabled", True)
        self.declare_parameter("scan_kalman_process_variance", 0.02)
        self.declare_parameter("scan_kalman_measurement_variance", 0.01)
        self.declare_parameter("scan_kalman_innovation_gate_m", 0.30)
        self.declare_parameter("scan_kalman_reset_after_s", 0.5)
        # ADR-058: bù chuyển động từng tia bằng gyro Z + body twist trước khi
        # SLAM/AMCL/Nav2 dùng /scan/local. Mặc định TẮT (luật 4 AGENTS.md).
        self.declare_parameter("scan_deskew_enabled", False)
        self.declare_parameter("scan_deskew_max_imu_age_s", 0.15)
        self.declare_parameter("scan_deskew_max_yaw_span_rad", 0.35)
        self.declare_parameter("scan_deskew_max_translation_m", 0.15)
        self.declare_parameter("scan_deskew_min_valid_ratio", 0.85)
        # Nav2 must not keep driving from an old obstacle map when scans stop
        # arriving over the tunnel. Keep jitter margin, then stop on stale data.
        self.declare_parameter("nav_scan_timeout_s", 0.75)
        self.declare_parameter("nav_max_xy_speed_mps", 0.25)
        self.declare_parameter("nav_max_lateral_speed_mps", 0.18)
        self.declare_parameter("nav_max_rotation_radps", 1.1)
        self.declare_parameter("nav_speed_scale", 1.0)
        # ADR-041/076: YOLO (/scene.person_near) thấy người gần ⇒ Nav2 tối đa nav_person_speed_pct %. Mặc định TẮT (luật 4);
        # run_robot.sh bật qua MECANUM_NAV_PERSON_SLOW=1 khi chạy nhận diện vật thể.
        # ADR-076: hold 3.5 s (control_logic.NAV_PERSON_HOLD_S) tránh chatter 40 % ↔ 100 % khi /scene chạy 2 Hz lúc AI busy.
        self.declare_parameter("nav_person_slowdown", os.environ.get("MECANUM_NAV_PERSON_SLOW", "0") == "1")
        self.declare_parameter("nav_person_speed_pct", 40.0)
        # Lowest wheel speed the motors track smoothly with the integral PID
        # (ADR-016). Smaller Nav2 commands are lifted to it; 0 disables.
        self.declare_parameter("nav_min_wheel_rpm", 16.0)
        # ADR-146: deadzone chỉ cho nhiễu thật; lệnh tiếp cận đích nhỏ được nâng lên sàn RPM.
        self.declare_parameter("nav_tiny_cmd_xy_mps", 0.008)
        self.declare_parameter("nav_tiny_cmd_wz_radps", 0.03)
        self.declare_parameter("nav_pwm_limit", 200)
        self.declare_parameter("manual_pwm_limit", MANUAL_PWM_MIN)
        self.declare_parameter("heading_hold_kp", 1.2)
        self.declare_parameter("heading_hold_ki", 0.15)
        self.declare_parameter("heading_hold_kd", 0.05)
        self.declare_parameter("heading_hold_max_wz", 0.12)
        self.declare_parameter("heading_hold_deadband_deg", 0.8)
        # Closed-loop auto-activation: once all four encoder polarities are
        # locked the wheel-speed loop is safe to close, so the STM32's CCC can
        # balance the wheels without waiting for a manual checkbox click.
        self.declare_parameter("auto_pid_on_polarity_lock", True)
        # Encoder-driven PWM trim learning (slow per-wheel feed-forward
        # bias).  See drive_correction.WheelTrimLearner.
        self.declare_parameter("auto_wheel_trim", True)
        # ADR-084: opt-in, mặc định TẮT. Dashboard publishes Bool lên topic cùng tên.
        self.declare_parameter("slam_teleop_smoothing", os.environ.get("MECANUM_SLAM_TELEOP_SMOOTH", "0") == "1")
        vehicle_values = {
            key: float(self.get_parameter(key).value)
            for key in (
                "mass_kg", "wheel_diameter_m", "chassis_length_m", "chassis_width_m",
                "wheelbase_m", "track_width_m", "encoder_ppr_motor", "gear_ratio",
                "max_motor_rpm",
            )
        }
        # ADR-044: tab "Thông số xe" lưu ~/.config/mecanum_robot/vehicle.yaml — có file thì đè robot.yaml.
        from . import vehicle_store
        if vehicle_store.store_path().is_file():
            stored = vehicle_store.load()
            for key in vehicle_values:
                vehicle_values[key] = float(stored.get(key, vehicle_values[key]))
            self.get_logger().info(f"Thông số xe từ {vehicle_store.store_path()} (tab Thông số xe)")
        parameter_cpr = tuple(
            float(self.get_parameter(f"encoder_cpr_{wheel}").value)
            for wheel in ("fl", "fr", "rl", "rr")
        )
        self.default_encoder_cpr = validate_encoder_cpr(parameter_cpr)
        self.encoder_calibration_file = encoder_calibration_path()
        vehicle_values["encoder_counts_per_wheel_rev"] = load_encoder_cpr(
            self.encoder_calibration_file, self.default_encoder_cpr
        )
        self.vehicle = VehicleConfig(**vehicle_values)
        self.vehicle.validate()
        self.motor_polarity_file = motor_polarity_path()
        self.motor_polarity = load_motor_polarity(self.motor_polarity_file)
        # Per-wheel speed-PID gains and PWM trims.  Without them the STM32
        # has no speed regulation at all: the roller coupling drags the idle
        # wheels and the inner wheels of a mecanum arc overspeed by ~2x, so
        # the wheel pattern no longer describes the motion.
        self.wheel_pid_file = wheel_pid_path()
        # ``wheel_trim`` is None when no calibrated trim is stored: the
        # auto-learner then refines the wheels on its own.
        self.wheel_pid, self.wheel_trim = load_wheel_pid(self.wheel_pid_file)
        if self.encoder_calibration_file.exists():
            self.get_logger().info(
                "Đã nạp CPR đã lưu FL/FR/RL/RR="
                + "/".join(f"{value:g}" for value in self.vehicle.encoder_counts_per_wheel_rev)
            )

        self.esp_tx = self.create_publisher(String, "/robot/bridge/esp32/tx", COMMAND_QOS)
        self.stm_tx = self.create_publisher(String, "/robot/bridge/stm32/tx", COMMAND_QOS)
        # Pi-local configuration channel (encoder polarity for the Pi's RPM4
        # relay); never forwarded to a serial port by the bridge.
        self.pi_tx = self.create_publisher(String, "/robot/bridge/pi/tx", COMMAND_QOS)
        self.esp_pub = self.create_publisher(String, "/robot/esp32/telemetry", SENSOR_QOS)
        self.stm_pub = self.create_publisher(String, "/robot/stm32/telemetry", SENSOR_QOS)
        self.status_pub = self.create_publisher(String, "/robot/gateway/status", SENSOR_QOS)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", STATE_QOS)
        self.odom_raw_pub = self.create_publisher(Odometry, "/odom_raw", STATE_QOS)
        # Path is generated from scan-matched SLAM poses, never encoder-only
        # motion: lifted/spinning wheels are not evidence of travel on ground.
        self.path_pub = self.create_publisher(Path, "/robot/path", STATE_QOS)
        self.trail = Path()
        self.last_trail_point = None
        # Separate EKF odometry trail for direct comparison with the
        # scan-matched SLAM path. It is visualization-only and never feeds
        # back into the estimator or motion controller.
        self.odom_path_pub = self.create_publisher(Path, "/robot/odom_path", STATE_QOS)
        self.odom_trail = Path()
        self.last_odom_trail_pose = None
        self.last_slam_pose = None
        self.last_slam_pose_time = 0.0
        self.last_slam_pose_receipt = 0.0
        self.last_imu_dynamic_accel = 0.0
        # Scans are re-stamped onto the laptop clock in on_scan. EKF TF can
        # trail the raw-odometry heartbeat, so keep correctly stamped scans
        # queued until odom -> laser is available instead of publishing a
        # future-dated scan that RViz/SLAM cannot transform yet. Keep only the
        # newest pending scan: replaying a backlog adds control latency and
        # obstacle positions from old scans are less useful than a dropped scan.
        self.local_scan_pub = self.create_publisher(LaserScan, "/scan/local", LATEST_SCAN_QOS)
        # Visualization-only copy: RViz's rainbow LaserScan coloring needs an
        # intensity channel, while some C1M1 scan sources leave it empty.
        # Populate that copy from range without changing /scan/local consumed
        # by SLAM and Nav2.
        self.visual_scan_pub = self.create_publisher(LaserScan, "/scan/visual", STATE_QOS)
        self.visual_scan_wait_logged = False
        self.pending_tf_scans = deque(maxlen=1)
        # EKF gets a yaw stream held at the last encoder-confirmed heading
        # during ESP32 outages; the unmodified IMU remains for other logic.
        from .imu_timestamp_sync import IMU_QOS     # ADR-047: không mất mẫu IMU khi executor bận
        self.imu_ekf_pub = self.create_publisher(Imu, "/imu/ekf", IMU_QOS)
        # One persistent CUBE_LIST marker per occupancy class replaces its
        # previous snapshot on every map update. PointCloud2 with a nonzero
        # decay time briefly rendered multiple complete map snapshots at once,
        # which looked like doubled walls while SLAM expanded/corrected the map.
        self.map_markers_pub = self.create_publisher(
            MarkerArray, "/map/visual_markers", MAP_VISUAL_QOS
        )
        self.global_costmap_cloud_pub = self.create_publisher(
            PointCloud2, "/global_costmap/visual_cloud", MAP_VISUAL_QOS
        )
        self.local_costmap_cloud_pub = self.create_publisher(
            PointCloud2, "/local_costmap/visual_cloud", MAP_VISUAL_QOS
        )
        # ADR-023: RViz vẽ costmap bằng display Map gốc (Color Scheme "costmap") từ bản relay
        # nguyên vẹn này; controller không xử lý từng ô nữa. Cloud cũ chỉ còn là dự phòng
        # (param costmap_cloud_enabled) cho máy mà shader Map không chạy.
        self.global_costmap_grid_pub = self.create_publisher(
            OccupancyGrid, "/global_costmap/costmap_visual", MAP_VISUAL_QOS
        )
        self.local_costmap_grid_pub = self.create_publisher(
            OccupancyGrid, "/local_costmap/costmap_visual", MAP_VISUAL_QOS
        )
        # auto: cloud khi RViz vẽ bằng llvmpipe (display Map lỗi shader), Map gốc khi có GPU — cùng điều kiện
        # với graphics.stable_graphics_env() mà RViz dùng. Ép tay: costmap_render:=cloud|grid.
        self.declare_parameter("costmap_render", "auto")
        self.declare_parameter("costmap_cloud_enabled", False)   # tên cũ, vẫn nhận
        from .graphics import stable_graphics_env
        self.costmap_render = costmap_render_mode(
            str(self.get_parameter("costmap_render").value), bool(stable_graphics_env()),
            bool(self.get_parameter("costmap_cloud_enabled").value))
        self.costmap_cloud_enabled = self.costmap_render == "cloud"
        self.get_logger().info({
            "mesh": "Costmap RViz: lưới tam giác mịn (node costmap_visualizer, llvmpipe)",
            "cloud": "Costmap RViz: cloud PointCloud2 (ép tay)",
            "grid": "Costmap RViz: display Map gốc (GPU)",
        }[self.costmap_render])
        self.nav2_speed_limit_pub = self.create_publisher(
            SpeedLimit, "/robot/nav2_speed_limit", COMMAND_QOS
        )
        self.nav_person_slowdown = bool(self.get_parameter("nav_person_slowdown").value)
        self.nav_person_speed_pct = float(self.get_parameter("nav_person_speed_pct").value)
        # ADR-084: trạng thái opt-in; dashboard có thể đổi runtime qua Bool topic.
        self.slam_teleop_smoothing = bool(self.get_parameter("slam_teleop_smoothing").value)
        self.last_person_near = None            # monotonic lúc YOLO báo người gần gần nhất
        self.nav_person_slowed = False
        if self.nav_person_slowdown:
            self.create_subscription(String, "/scene", self.on_scene_person, 1)
            self.create_timer(0.5, self.refresh_person_slowdown)
        self.costmap_visualization_enabled = False
        self._costmap_visibility_pending = False
        self.latest_global_costmap = None
        self.latest_local_costmap = None
        self.latest_global_costmap_cloud = None
        self.latest_local_costmap_cloud = None
        self.last_global_costmap_cloud_publish = 0.0
        self.last_local_costmap_cloud_publish = 0.0
        self.last_global_costmap_receipt = 0.0
        self.last_local_costmap_receipt = 0.0
        rviz_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.costmap_visibility_status_pub = self.create_publisher(
            String, "/robot/rviz_costmap_visibility/status", rviz_state_qos
        )
        self.range_pubs = [self.create_publisher(Range, f"/ultrasonic/{n}", STATE_QOS) for n in self.SENSOR_NAMES]
        # Match the Pi bridge's RELIABLE encoder writer. A BEST_EFFORT reader
        # can lose a long burst over the Wi-Fi tunnel and falsely mark a
        # stationary encoder stream stale even though the Pi keeps publishing.
        self.esp_raw_subscription = self.create_subscription(
            String, "/robot/bridge/esp32/rx", self.on_esp_raw, ENCODER_SUB_QOS
        )
        self.stm_raw_subscription = self.create_subscription(
            # BEST_EFFORT readers match both the current reliable Pi writer
            # and older gateways whose writer still offers BEST_EFFORT.
            String, "/robot/bridge/stm32/rx", self.on_stm_raw, SENSOR_QOS
        )
        self.create_subscription(
            String, "/robot/hardware/status", self.on_hardware_status, SENSOR_QOS
        )
        self.scan_subscription = self.create_subscription(
            LaserScan, "/scan", self.on_scan, SENSOR_QOS
        )
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_slam_pose, SENSOR_QOS)
        self.create_subscription(Odometry, "/odom", self.on_fused_odom, STATE_QOS)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_SNAPSHOT_QOS)
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.on_global_costmap, STATE_QOS
        )
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self.on_local_costmap, STATE_QOS
        )
        self.create_subscription(
            String,
            "/robot/rviz_costmap_visibility",
            self.on_costmap_visibility,
            rviz_state_qos,
        )
        # The Madgwick-filtered IMU (not the raw driver output) feeds the motion
        # validator: the same attitude the EKF trusts is used to decide whether
        # a reported wheel twist is a real chassis motion or just spinning wheels.
        self.create_subscription(Imu, "/imu/data", self.on_imu, IMU_QOS)
        # Nav2's velocity smoother feeds Collision Monitor first. Only the
        # monitor's filtered output is allowed to reach the wheel controller.
        self.create_subscription(Twist, "/cmd_vel_safe", self.on_cmd_vel, COMMAND_QOS)
        # Diagnostic copy before Collision Monitor. Never sent to the wheel
        # driver; comparing it with /cmd_vel_safe shows whether low output came
        # from DWB or from the safety filter.
        self.latest_nav_raw_cmd = None
        self.latest_nav_raw_cmd_time = 0.0
        self.create_subscription(Twist, "/cmd_vel", self.on_nav_raw_cmd, COMMAND_QOS)
        self.create_subscription(
            Twist, "/cmd_vel_teleop", self.on_gamepad_cmd_vel, COMMAND_QOS
        )
        self.create_subscription(
            Twist, "/cmd_vel_dashboard", self.on_dashboard_cmd_vel, COMMAND_QOS
        )
        self.create_subscription(
            Twist, "/cmd_vel_mit", self.on_mit_cmd_vel, COMMAND_QOS
        )
        # ADR-030: local AI assistant (mode NL). Accepted only while mode == NL;
        # same safety envelope as MANUAL. The red STOP button ends it.
        self.last_nl_reject_log = 0.0
        self.create_subscription(
            Twist, "/cmd_vel_nl", self.on_nl_cmd_vel, COMMAND_QOS
        )
        self.mit_enabled = False
        self.create_subscription(
            Bool, "/robot/mit/enabled", self.on_mit_enabled, COMMAND_QOS
        )
        # ADR-084: opt-in mượt tay cầm khi SLAM; mặc định false, dashboard đổi runtime.
        self.create_subscription(
            Bool, SLAM_TELEOP_SMOOTH_TOPIC, self.on_slam_teleop_smoothing, COMMAND_QOS
        )
        self.nav_speed_scale = max(
            0.30, min(1.0, float(self.get_parameter("nav_speed_scale").value))
        )
        self.nav_pwm_limit = max(       # ADR-039: thanh Nav2 riêng 100–200
            PWM_MIN, min(MANUAL_PWM_MAX, int(self.get_parameter("nav_pwm_limit").value))
        )
        self.manual_pwm_limit = max(
            MANUAL_PWM_MIN, min(MANUAL_PWM_MAX, int(self.get_parameter("manual_pwm_limit").value))
        )
        self.nav_tiny_cmd_xy_mps = max(
            0.0, float(self.get_parameter("nav_tiny_cmd_xy_mps").value)
        )
        self.nav_tiny_cmd_wz_radps = max(
            0.0, float(self.get_parameter("nav_tiny_cmd_wz_radps").value)
        )
        self.nav_min_wheel_rpm = max(
            0.0, float(self.get_parameter("nav_min_wheel_rpm").value)
        )
        caps = self.nav_speed_caps()
        self.nav_max_xy_speed_mps = max(
            0.01, min(caps[0], float(self.get_parameter("nav_max_xy_speed_mps").value) * caps[3])
        )
        self.nav_max_lateral_speed_mps = max(
            0.01, min(caps[1], float(self.get_parameter("nav_max_lateral_speed_mps").value) * caps[3])
        )
        self.nav_max_rotation_radps = max(
            0.05, min(caps[2], float(self.get_parameter("nav_max_rotation_radps").value) * caps[3])
        )
        self.create_subscription(
            Float32, "/robot/nav_speed_scale", self.on_nav_speed_scale, COMMAND_QOS
        )
        self.create_subscription(
            Int32, "/robot/nav_pwm_limit", self.on_nav_pwm_limit, COMMAND_QOS
        )
        self.create_subscription(
            Int32, "/robot/manual_pwm_limit", self.on_manual_pwm_limit, COMMAND_QOS
        )
        self.create_subscription(
            Float32MultiArray, "/robot/nav_speed_limits",
            self.on_nav_speed_limits, COMMAND_QOS,
        )
        self.create_subscription(String, "/robot/command", self.on_command, COMMAND_QOS)
        self.create_subscription(String, "/robot/reset_pose", self.on_reset_pose, COMMAND_QOS)

        self.mode = "STOP"
        self.lidar_yaw_offset = math.radians(float(self.get_parameter("lidar_yaw_offset_deg").value))
        self.last_odom_time: Optional[float] = None
        self.latest_odom_stamp = None
        self.last_odom_output_time = 0.0
        # Anchor incoming scans to the EKF clock that also drives odom->base TF.
        self.latest_fused_odom_stamp = None
        self.last_fused_odom_receipt = 0.0
        self.last_encoder_counts = None
        self.last_encoder_sample_metadata = None
        self.encoder_timing_valid = True
        self.encoder_motion_gap_count = 0
        self.encoder_fresh_timeout_s = max(
            0.1, float(self.get_parameter("encoder_fresh_timeout_s").value)
        )
        self.encoder_stale_active = True
        self.imu_ekf_yaw_offset = 0.0
        self.imu_ekf_yaw_hold = None
        self.imu_ekf_yaw_gated = True
        # Raw wheel-only odometry state (FL/FR/RL/RR): per-wheel angular rate
        # and the integrated relative pose.  Seeded at zero on reset; the
        # fused /odom pose is still owned by robot_localization.
        self.wheel_rad_s = [0.0, 0.0, 0.0, 0.0]
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        # The ESP32 refreshes its encoder counters on its own schedule, and
        # that schedule is what a count delta has to be divided by.  Measured
        # on the running robot the period is ~64 ms, not the nominal 50 ms:
        # the ESP32 main loop also serves the four ultrasonic sensors, whose
        # ``pulseIn`` waits up to 18 ms each, so the encoder refresh slips
        # past the 50 ms gate and the telemetry frames arrive even later.
        # Dividing by the true period removed the remaining 9 % speed error
        # of the odometry.
        self.encoder_sample_period_s = float(
            self.get_parameter("encoder_sample_period_s").value
        )
        # Isolated short returns that survive the driver are removed before
        # the scan reaches SLAM/Nav2 (0.3 m threshold, measured on the robot
        # as 0.5 % of the samples).
        self.scan_speckle_distance_m = float(
            self.get_parameter("scan_speckle_distance_m").value
        )
        self.scan_latency_gate = ScanLatencyGate(
            float(self.get_parameter("scan_max_extra_latency_s").value),
            float(self.get_parameter("scan_latency_window_s").value),
        )
        self.late_scans_dropped = 0
        self.scan_kalman_enabled = bool(
            self.get_parameter("scan_kalman_enabled").value
        )
        self.scan_kalman = KalmanRangeFilter(
            process_variance=float(self.get_parameter("scan_kalman_process_variance").value),
            measurement_variance=float(self.get_parameter("scan_kalman_measurement_variance").value),
            innovation_gate_m=float(self.get_parameter("scan_kalman_innovation_gate_m").value),
            reset_after_s=float(self.get_parameter("scan_kalman_reset_after_s").value),
        )
        self.scan_deskew_enabled = bool(self.get_parameter("scan_deskew_enabled").value)
        self.scan_deskew_max_imu_age_s = float(
            self.get_parameter("scan_deskew_max_imu_age_s").value
        )
        self.scan_deskew_max_yaw_span_rad = float(
            self.get_parameter("scan_deskew_max_yaw_span_rad").value
        )
        self.scan_deskew_max_translation_m = float(
            self.get_parameter("scan_deskew_max_translation_m").value
        )
        self.scan_deskew_min_valid_ratio = float(
            self.get_parameter("scan_deskew_min_valid_ratio").value
        )
        self.scan_deskew_status = {
            "applied": False,
            "reason": "disabled" if not self.scan_deskew_enabled else "waiting",
            "yaw_span_rad": 0.0,
            "translation_span_m": 0.0,
            "valid_ratio": 1.0,
        }
        try:
            configured_encoder_polarity = validate_motor_polarity(
                self.get_parameter("encoder_polarity").value
            )
        except ValueError as exc:
            configured_encoder_polarity = DEFAULT_MOTOR_POLARITY
            self.get_logger().warning(
                f"encoder_polarity không hợp lệ; dùng dấu mặc định tạm thời: {exc}"
            )
        self.encoder_polarity = list(configured_encoder_polarity)
        self.encoder_polarity_votes = [0, 0, 0, 0]
        self.encoder_polarity_locked = [True, True, True, True]
        self.encoder_target_sign = [0, 0, 0, 0]
        self.encoder_target_since = [0.0, 0.0, 0.0, 0.0]
        self.target_rpm = [0.0, 0.0, 0.0, 0.0]
        self.last_esp_time = 0.0
        # Thoi diem nhan frame STM32 raw cuoi cung (ESP32 co san last_esp_time
        # o dong 255).  Dung de tinh tuoi cua link serial tren CHINH may laptop,
        # vi payload cua Pi chi cho biet co serial port dang mo hay khong.
        self.last_stm_time = 0.0
        self.stm_telemetry = {}
        self.last_command_time = time.monotonic()
        self.last_pid_reassert_time = 0.0
        self.last_nav_command_log = 0.0
        self.last_teleop_command_log = 0.0
        self.last_teleop_reject_log = 0.0
        self.manual_source_conflict_log = 0.0
        self.manual_command_source = None
        self.manual_command_source_until = 0.0
        self.last_mit_reject_log = 0.0
        self.last_nav_mode_reject_log = 0.0
        self.last_vehicle_sync = 0.0
        self.last_motor_polarity_sync = 0.0
        self.last_wheel_pid_sync = 0.0
        # Live PID gains echoed by the STM32 telemetry ({"FL": (kp, ki, kd),
        # ...}); used to re-push config only when it actually drifted (e. a
        # restart zeroed it) instead of blind-resending every 2 s.
        self.stm_telemetry_gains = None
        # Staggered PIDW queue: back-to-back PIDW frames overflow the STM32's
        # small RX buffer and get dropped (known 0.12 s spacing requirement).
        self._pidw_queue: list = []
        self._pidw_next_at = 0.0
        self.esp_data: Dict = {}
        self.hardware_status: Dict = {}
        self.hardware_status_time = 0.0
        self.last_link_rematch = {"esp32": 0.0, "stm32": 0.0}
        self.protocol_errors = {"esp32": 0, "stm32": 0}

        self.brake_cm = [45.0, 30.0, 30.0, 35.0]
        self.stop_cm = [25.0, 18.0, 18.0, 20.0]
        self.auto_pwm = 130
        self.auto_min_pwm = 100
        self.auto_reverse_pwm = 115
        self.auto_reverse_time_s = 0.8
        self.servo_left, self.servo_center, self.servo_right = 170, 90, 10
        self.auto_state = "CRUISE"
        self.auto_deadline = 0.0
        self.auto_angle = 0.0
        self.auto_output_pwm = 0
        self.auto_reason = "STOP"
        self.scan_left = self.scan_right = None
        self.reverse_start_front = None
        self.escape_turn_direction = 1.0
        self.next_random_change = 0.0
        self.manual_angle = 0.0
        self.manual_pwm = 0
        self.measured_rpm = None
        self.body_vx = self.body_vy = self.body_wz = 0.0
        self.last_auto_command = None
        self.last_auto_send_time = 0.0
        self.pid_enabled = False
        # Closed-loop auto-activation fires once per controller run, only
        # after every encoder polarity has been learned from real motion.
        self.auto_pid_enabled = bool(self.get_parameter("auto_pid_on_polarity_lock").value)
        self.auto_pid_applied = False
        # Last body command, replayed after PIDEN (which resets the STM32's
        # control kind) so enabling the loop mid-drive does not stall a wheel.
        self.last_wheel_command = (0.0, 0.0, 0.0, "MANUAL")
        # Heading hold from the Madgwick-filtered IMU.
        self.heading_hold_enabled = bool(self.get_parameter("heading_hold_enabled").value)
        self.heading_hold = HeadingHold(
            kp=float(self.get_parameter("heading_hold_kp").value),
            ki=float(self.get_parameter("heading_hold_ki").value),
            kd=float(self.get_parameter("heading_hold_kd").value),
            max_correction_rad_s=float(self.get_parameter("heading_hold_max_wz").value),
            deadband_rad=math.radians(
                float(self.get_parameter("heading_hold_deadband_deg").value)
            ),
        )
        self._hold_last_update = 0.0
        self.imu_yaw_rad = 0.0
        self.last_imu_yaw_time = 0.0
        # Encoder-driven PWM trim learning, persisted across restarts.
        self.auto_wheel_trim_enabled = bool(self.get_parameter("auto_wheel_trim").value)
        self.trim_file = wheel_trim_path()
        self.trim_learner = WheelTrimLearner()
        self.trim_learner.set_trims(load_wheel_trim(self.trim_file))
        self.last_trim_sync = 0.0
        self.last_polarity_sync = 0.0
        # True while the operator is manually driving the loop from the
        # "Hiệu chuẩn bánh" tab (Manual PWM / Speed Control). While set, the
        # auto-closed-loop and heartbeat resync stay quiet so they don't fight
        # the operator's explicit PIDEN/CTRL decisions; cleared on STOP/MODE.
        self.manual_loop_override = False
        # True once the Pi advertises its local RPM4 relay; until then the
        # laptop keeps its own (Wi-Fi-latent) feedback path as a fallback.
        self.pi_relays_rpm = False
        self.last_stm32_connected: Optional[bool] = None
        self.lidar_cm = (None, None, None, None)
        self.last_scan_time = 0.0
        self.node_start_time = time.monotonic()
        self.last_nav_scan_time = 0.0
        self.last_scan_rematch = 0.0
        self.last_scan_tf_warning = 0.0
        self.scan_input_logged = False
        self.nav_scan_logged = False
        self.empty_map_logged = False
        self.map_render_logged = False
        self.nav_scan_timeout_s = max(
            0.25, float(self.get_parameter("nav_scan_timeout_s").value)
        )
        self.nav_scan_stale = False
        self.nav_encoder_stale = False
        self.imu_gyro_z = 0.0
        self.last_imu_time = 0.0
        self.motion_guard_imu_timeout_s = float(
            self.get_parameter("motion_guard_imu_timeout_s").value
        )
        self.motion_validator = MotionValidator(
            enabled=bool(self.get_parameter("motion_guard_enabled").value),
            manual_only=bool(self.get_parameter("motion_guard_manual_only").value),
            translation_threshold_mps=float(self.get_parameter("motion_guard_speed_mps").value),
            rotation_threshold_rad_s=float(self.get_parameter("motion_guard_yaw_rate_rad_s").value),
            accel_threshold_mps2=float(self.get_parameter("motion_guard_accel_mps2").value),
            gyro_threshold_rad_s=float(self.get_parameter("motion_guard_gyro_rad_s").value),
            slip_debounce_s=float(self.get_parameter("motion_guard_debounce_s").value),
        )
        self.motion = MotionAssessment(
            moving=False, slip=False, gated=False, reason="init",
            translation_mps=0.0, rotation_rad_s=0.0, imu_active=False,
        )

        self.create_timer(0.02, self.control_tick)
        self.create_timer(0.02, self.publish_tf_ready_scans)
        self.create_timer(0.10, self.heartbeat)
        self.create_timer(0.10, self.refresh_costmap_visual_clouds)
        self.create_timer(0.10, self.publish_initial_frame)
        self.create_timer(0.20, self.publish_status)
        self.create_timer(1.0, self.check_publisher_health)
        self.create_timer(1.0, self.recover_stale_hardware_subscriptions)
        self.get_logger().info("Thuật toán điều khiển/odometry/avoidance đang chạy trên laptop")

    def on_reset_pose(self, msg: String) -> None:
        if msg.data.strip().upper() not in ("RESET", "TRUE", "1"):
            return
        self.last_encoder_counts = None
        self.last_encoder_sample_metadata = None
        self.last_odom_time = None
        self.wheel_rad_s = [0.0, 0.0, 0.0, 0.0]
        self.odom_x = self.odom_y = self.odom_yaw = 0.0
        self.trail.poses.clear()
        self.last_trail_point = None
        self.last_slam_pose = None
        self.last_slam_pose_time = 0.0
        self.motion_validator.reset()
        self.pending_tf_scans.clear()
        self.get_logger().info("Đã đặt lại mốc delta encoder và pose odometry thô; pose hợp nhất vẫn do EKF quản lý.")

    def on_imu(self, msg: Imu) -> None:
        """Track the Madgwick-filtered chassis motion for the slip guard."""
        accel = msg.linear_acceleration
        accel_values = (float(accel.x), float(accel.y), float(accel.z))
        if all(math.isfinite(value) for value in accel_values):
            # Motion/vibration indicator: a chassis that is really driving
            # (loaded wheels on the floor) always shows some dynamic
            # acceleration; a lifted/near-frictionless chassis stays quiet.
            magnitude = math.sqrt(sum(value * value for value in accel_values))
            self.last_imu_dynamic_accel = 0.85 * self.last_imu_dynamic_accel + 0.15 * abs(magnitude - 9.80665)
        gyro_z = float(msg.angular_velocity.z)
        if math.isfinite(gyro_z) and abs(gyro_z) <= 15.0:
            # Rotation is owned by imu_filter_madgwick + robot_localization; the
            # controller only reads it to corroborate real chassis motion.
            self.imu_gyro_z = gyro_z
        self.last_imu_time = time.monotonic()
        # Chassis yaw for the heading-hold loop.  sensor_msgs convention marks
        # a missing orientation estimate with covariance[0] < 0 (the raw MPU
        # driver does this); only the Madgwick filter fills the quaternion in.
        orientation = msg.orientation
        quat = (orientation.x, orientation.y, orientation.z, orientation.w)
        if msg.orientation_covariance[0] >= 0.0 and all(
            math.isfinite(value) for value in quat
        ) and math.sqrt(sum(value * value for value in quat)) > 1e-6:
            x, y, z, w = quat
            raw_yaw = math.atan2(
                2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)
            )
            self.imu_yaw_rad = raw_yaw
            self.last_imu_yaw_time = time.monotonic()

            # MPU6050 has no absolute heading reference. If encoder frames
            # stop, Madgwick's integrated yaw can keep moving while the robot
            # is stationary. Hold EKF yaw at the last encoder-confirmed value;
            # when encoders return, rebase the IMU so yaw resumes continuously.
            encoder_fresh = (
                self.last_esp_time > 0.0
                and time.monotonic() - self.last_esp_time <= self.encoder_fresh_timeout_s
            )
            if not encoder_fresh:
                if not self.imu_ekf_yaw_gated or self.imu_ekf_yaw_hold is None:
                    self.imu_ekf_yaw_hold = self.imu_ekf_yaw_offset + raw_yaw
                self.imu_ekf_yaw_gated = True
                output_yaw = self.imu_ekf_yaw_hold
            else:
                if self.imu_ekf_yaw_gated and self.imu_ekf_yaw_hold is not None:
                    self.imu_ekf_yaw_offset = math.atan2(
                        math.sin(self.imu_ekf_yaw_hold - raw_yaw),
                        math.cos(self.imu_ekf_yaw_hold - raw_yaw),
                    )
                    self.imu_ekf_yaw_gated = False
                output_yaw = self.imu_ekf_yaw_offset + raw_yaw
                self.imu_ekf_yaw_hold = output_yaw

            ekf_msg = copy.deepcopy(msg)
            # Keep a planar quaternion for diagnostics and heading hold. The
            # EKF configuration consumes gyro Z rate, not this integrated yaw.
            ekf_msg.orientation.x = 0.0
            ekf_msg.orientation.y = 0.0
            ekf_msg.orientation.z = math.sin(0.5 * output_yaw)
            ekf_msg.orientation.w = math.cos(0.5 * output_yaw)
            # Calibration noise from a stationary startup window measures
            # high-frequency white noise, not residual temperature/bias drift.
            # Keep a realistic floor so the encoder yaw-rate measurement can
            # correct that low-frequency gyro error in robot_localization.
            gyro_yaw_variance_floor = max(
                1.0e-7,
                float(self.get_parameter("imu_gyro_yaw_variance_floor").value),
            )
            ekf_msg.angular_velocity_covariance[8] = max(
                float(ekf_msg.angular_velocity_covariance[8]),
                gyro_yaw_variance_floor,
            )
            # The gyro rate is fused by robot_localization. If encoder
            # telemetry is stale there is no independent motion evidence to
            # distinguish real rotation from MPU6050 bias, so hold yaw with a
            # zero-rate measurement until wheel telemetry returns.
            if not encoder_fresh:
                ekf_msg.angular_velocity.z = 0.0
                ekf_msg.angular_velocity_covariance[8] = 0.01
            self.imu_ekf_pub.publish(ekf_msg)
        else:
            ekf_msg = copy.deepcopy(msg)
            ekf_msg.orientation_covariance[0] = -1.0
            self.imu_ekf_pub.publish(ekf_msg)

    def on_slam_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """Publish a ground-truth-like path only from fresh, credible LiDAR SLAM poses."""
        now = time.monotonic()
        frame = msg.header.frame_id.lstrip("/")
        pose = msg.pose.pose
        x, y = float(pose.position.x), float(pose.position.y)
        covariance = msg.pose.covariance
        max_variance = float(self.get_parameter("slam_pose_max_xy_variance").value)
        if (frame != "map" or not math.isfinite(x) or not math.isfinite(y)
                or not math.isfinite(covariance[0]) or not math.isfinite(covariance[7])
                or covariance[0] < 0.0 or covariance[7] < 0.0
                or covariance[0] > max_variance or covariance[7] > max_variance):
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0 or (self.last_slam_pose_time and stamp <= self.last_slam_pose_time):
            return
        if self.last_slam_pose_receipt and now - self.last_slam_pose_receipt > 0.75:
            # SLAM pause/restart: rebase rather than drawing across a stale gap.
            self.last_slam_pose = None
            self.last_trail_point = None
            self.trail.poses.clear()
        previous = self.last_slam_pose
        previous_stamp = self.last_slam_pose_time
        self.last_slam_pose, self.last_slam_pose_time = (x, y), stamp
        self.last_slam_pose_receipt = now
        local_stamp = self.get_clock().now().to_msg()
        if previous is None:
            anchor = PoseStamped()
            anchor.header.stamp, anchor.header.frame_id = local_stamp, "map"
            anchor.pose = pose
            if not self.trail.poses:
                self.trail.poses.append(anchor)
            self.last_trail_point = (x, y)
            self._previous_slam_stamp = stamp
            self.trail.header.frame_id = "map"
            self.trail.header.stamp = local_stamp
            self.path_pub.publish(self.trail)
            return

        dt = stamp - previous_stamp
        self._previous_slam_stamp = stamp
        distance = math.hypot(x - previous[0], y - previous[1])
        max_speed = float(self.get_parameter("slam_path_max_speed_mps").value)
        # Scan matcher loop-closure jumps are rebased; they must not become a
        # fictitious straight segment across the map.
        if dt <= 0.0 or distance > max_speed * max(dt, 0.05) + 0.08:
            self._previous_slam_stamp = stamp
            self.last_trail_point = None
            self.trail.poses.clear()
            anchor = PoseStamped()
            anchor.header.stamp, anchor.header.frame_id = local_stamp, "map"
            anchor.pose = pose
            self.trail.poses.append(anchor)
            self.last_trail_point = (x, y)
            self.trail.header.stamp, self.trail.header.frame_id = local_stamp, "map"
            self.path_pub.publish(self.trail)
            return
        min_step = float(self.get_parameter("slam_path_min_step_m").value)
        if self.last_trail_point is None:
            self.last_trail_point = (x, y)
            return
        if math.hypot(x - self.last_trail_point[0], y - self.last_trail_point[1]) >= min_step:
            stamped = PoseStamped()
            stamped.header.stamp, stamped.header.frame_id = local_stamp, "map"
            stamped.pose = pose
            self.trail.poses.append(stamped)
            self.last_trail_point = (x, y)
            if len(self.trail.poses) > 4000:
                del self.trail.poses[:len(self.trail.poses) - 4000]
        self.trail.header.stamp, self.trail.header.frame_id = local_stamp, "map"
        self.path_pub.publish(self.trail)

    def on_fused_odom(self, msg: Odometry) -> None:
        """Keep an RViz-only trail of the EKF pose before map correction."""
        self.latest_fused_odom_stamp = copy.deepcopy(msg.header.stamp)
        self.last_fused_odom_receipt = time.monotonic()
        pose = msg.pose.pose
        x, y = float(pose.position.x), float(pose.position.y)
        q = pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            return
        if self.last_odom_trail_pose is not None:
            px, py, pyaw = self.last_odom_trail_pose
            dyaw = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
            if math.hypot(x - px, y - py) < 0.05 and abs(dyaw) < 0.08:
                return
        self.last_odom_trail_pose = (x, y, yaw)
        stamped = PoseStamped()
        stamped.header = copy.deepcopy(msg.header)
        stamped.pose = copy.deepcopy(pose)
        self.odom_trail.header.frame_id = msg.header.frame_id or "odom"
        self.odom_trail.header.stamp = copy.deepcopy(msg.header.stamp)
        self.odom_trail.poses.append(stamped)
        if len(self.odom_trail.poses) > 1000:
            del self.odom_trail.poses[:len(self.odom_trail.poses) - 1000]
        self.odom_path_pub.publish(self.odom_trail)

    def send_esp(self, command: str) -> None:
        self.esp_tx.publish(String(data=command))

    def send_stm(self, command: str) -> None:
        self.stm_tx.publish(String(data=command))

    def command_wheel_rpm(
        self, vx: float, vy: float, wz: float, mode: str,
        *, output_pwm_limit: Optional[int] = None, pwm_floor: Optional[int] = None,
    ) -> list:
        """Run Mecanum inverse kinematics on the laptop and command each wheel."""
        rpm = body_to_wheel_rpm(
            vx,
            vy,
            wz,
            self.vehicle.wheelbase_m,
            self.vehicle.track_width_m,
            self.vehicle.wheel_radius_m,
            self.vehicle.max_motor_rpm,
        )
        # The open-loop STM32 path snaps any nonzero PWM below 100 to the
        # traction floor (~23.5 RPM). Keep its deadband for open-loop driving,
        # but never erase low Nav2 commands while fresh encoder feedback and
        # the wheel-speed loop are active: Collision Monitor deliberately
        # reduces speed near obstacles, and zeroing that command deadlocks
        # path following/recovery.
        encoder_fresh = (
            self.last_esp_time > 0.0
            and time.monotonic() - self.last_esp_time <= 0.25
        )
        closed_loop_fresh = self.pid_enabled and encoder_fresh
        if not closed_loop_fresh:
            rpm = apply_open_loop_floor_deadband(rpm, self.vehicle.max_motor_rpm)
        self.target_rpm = rpm
        self.last_wheel_command = (float(vx), float(vy), float(wz), mode.upper())
        values = ",".join(f"{value:.3f}" for value in rpm)
        if output_pwm_limit is None:
            self.send_stm(f"WHEELRPM,{mode.upper()},{values}")
        else:
            is_manual_drive = self.mode in MANUAL_ENVELOPE_MODES
            # ADR-039: sàn 100 cho mọi chế độ (cả Nav2, trước 140 tự do / 120 Nav2), trần ≤ 200 (trần thật của firmware).
            pwm_floor = MANUAL_PWM_MIN if pwm_floor is None else int(pwm_floor)
            pwm_limit = max(pwm_floor, min(MANUAL_PWM_MAX, int(output_pwm_limit)))
            # Keep the original WHEELRPM prefix and four wheel fields so
            # older firmware still executes the motion; current firmware
            # applies the optional active-wheel PWM floor and ceiling.
            self.send_stm(
                f"WHEELRPM,{mode.upper()},{values},{pwm_limit},{pwm_floor}"
            )
        return rpm

    def on_esp_raw(self, msg: String) -> None:
        try:
            data = parse_json_line(msg.data.encode(), "esp32")
        except ProtocolError as exc:
            self.protocol_errors["esp32"] += 1
            self.get_logger().warning(f"ESP32 frame lỗi: {exc}", throttle_duration_sec=2.0)
            return
        self.last_esp_time = time.monotonic()
        self.esp_data = data
        # The Pi relays ESP32's safety decision directly to STM32, avoiding a
        # latency-sensitive round trip over Wi-Fi.
        rpm = data.get("rpm")
        if isinstance(rpm, list) and len(rpm) == 4:
            try:
                raw_rpm = [float(value) for value in rpm]
                self.update_encoder_polarity(raw_rpm)
                self.measured_rpm = [
                    value * sign for value, sign in zip(raw_rpm, self.encoder_polarity)
                ]
            except (TypeError, ValueError):
                self.measured_rpm = None
            # The Pi relays RPM4 to the STM32 locally (see hardware_bridge);
            # this Wi-Fi path only remains as a fallback for a Pi that does
            # not advertise the local relay yet.
            if self.pid_enabled and not self.pi_relays_rpm and self.measured_rpm is not None:
                self.send_stm(csv_command("RPM4", self.measured_rpm).strip())
            self.learn_wheel_trim()
            self.publish_motion(data, self.measured_rpm)
        self.publish_ranges(data)
        enriched = dict(data)
        enriched["auto"] = {
            "angle": round(self.auto_angle, 1), "pwm": self.auto_output_pwm,
            "reason": self.auto_reason, "state": self.auto_state,
            "scan_left_cm": self.scan_left, "scan_right_cm": self.scan_right,
            "planner_host": "ubuntu_laptop",
            "reverse_pwm": self.auto_reverse_pwm,
            "reverse_time_s": self.auto_reverse_time_s,
        }
        enriched["encoder_polarity"] = self.encoder_polarity
        # Report the controller's active calibration, not stale firmware defaults.
        enriched["encoder_cpr"] = list(self.vehicle.encoder_counts_per_wheel_rev)
        self.esp_pub.publish(String(data=json.dumps(enriched, separators=(",", ":"))))

    def on_stm_raw(self, msg: String) -> None:
        try:
            data = parse_json_line(msg.data.encode(), "stm32")
        except ProtocolError as exc:
            self.protocol_errors["stm32"] += 1
            self.get_logger().warning(f"STM32 frame lỗi: {exc}", throttle_duration_sec=2.0)
            return
        target = data.get("target_rpm")
        if isinstance(target, list) and len(target) == 4:
            try:
                self.target_rpm = [float(value) for value in target]
            except (TypeError, ValueError):
                pass
        kp_raw, ki_raw, kd_raw = data.get("pid_kp"), data.get("pid_ki"), data.get("pid_kd")
        if (
            isinstance(kp_raw, list) and isinstance(ki_raw, list)
            and isinstance(kd_raw, list)
            and len(kp_raw) == len(ki_raw) == len(kd_raw) == 4
        ):
            try:
                self.stm_telemetry_gains = {
                    wheel: (float(a), float(b), float(c))
                    for wheel, a, b, c in zip(
                        ("FL", "FR", "RL", "RR"), kp_raw, ki_raw, kd_raw
                    )
                }
            except (TypeError, ValueError):
                pass
        self.last_stm_time = time.monotonic()
        self.stm_telemetry = data
        self.stm_pub.publish(String(data=json.dumps(data, separators=(",", ":"))))

    def on_hardware_status(self, msg: String) -> None:
        try:
            value = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(value, dict):
            return
        self.hardware_status = value
        self.hardware_status_time = time.monotonic()
        # Track whether the Pi owns the RPM4 feedback relay; older gateway
        # builds without the relay fall back to the laptop's own Wi-Fi path.
        self.pi_relays_rpm = value.get("rpm_relay") == "esp32_to_stm32_local"
        connected = bool(value.get("stm32_connected"))
        if connected and self.last_stm32_connected is not True:
            # Covers both the first connect and a serial reconnect: the Pi's
            # initialize_safe_defaults clears PID and trims on every boot.
            self.resync_stm32()
        self.last_stm32_connected = connected

    def recover_stale_hardware_subscriptions(self) -> None:
        """Rematch DDS readers only when Pi UART telemetry is still healthy.

        The controller's stale-encoder path continues to publish zero odometry
        and hold yaw. This recovery only recreates a stalled ROS reader; it
        never resets a board, gateway, motor state, or safety watchdog.
        """
        now = time.monotonic()
        if now - self.hardware_status_time > 1.5:
            return

        # A tunnel flap can leave the laptop's DDS reader matched to the old
        # interface even after the Pi gateway and LiDAR have recovered. Rematch
        # only when Pi telemetry proves its own scan stream is fresh while this
        # laptop has received no scan for 2 s; do not restart the gateway or
        # touch the physical LiDAR process.
        try:
            pi_scan_age = float(self.hardware_status.get("lidar_age_s"))
        except (TypeError, ValueError):
            pi_scan_age = float("inf")
        local_scan_age = (
            now - self.last_scan_time if self.last_scan_time else float("inf")
        )
        if (
            math.isfinite(pi_scan_age)
            and pi_scan_age <= 1.0
            and local_scan_age > 2.0
            and now - self.last_scan_rematch >= 5.0
        ):
            self.last_scan_rematch = now
            self.destroy_subscription(self.scan_subscription)
            self.scan_subscription = self.create_subscription(
                LaserScan, "/scan", self.on_scan, SENSOR_QOS
            )
            self.get_logger().warning(
                f"Pi vẫn nhận LiDAR (tuổi {pi_scan_age:.2f}s) nhưng laptop mất /scan "
                f"({local_scan_age:.1f}s); đã nối lại subscriber DDS, không khởi động lại gateway."
            )
        elif (
            local_scan_age <= 1.0
            and now - self.node_start_time > 5.0
            and (
                not self.last_nav_scan_time
                or now - self.last_nav_scan_time > 2.0
            )
            and now - self.last_scan_tf_warning >= 10.0
        ):
            self.last_scan_tf_warning = now
            self.get_logger().warning(
                "/scan vẫn tới laptop nhưng /scan/local không được phát; kiểm tra TF odom->laser "
                "và nguồn /odom. Giữ dừng Nav2 cho tới khi scan qua được kiểm tra TF."
            )

        checks = (
            ("esp32", self.last_esp_time, "esp32_age_s", 1.0),
            ("stm32", self.last_stm_time, "stm32_age_s", 1.5),
        )
        for board, local_rx, pi_age_key, healthy_limit in checks:
            try:
                pi_age = float(self.hardware_status.get(pi_age_key))
            except (TypeError, ValueError):
                continue
            if not math.isfinite(pi_age) or pi_age > healthy_limit:
                continue
            if local_rx > 0.0 and now - local_rx < 2.5:
                continue
            if now - self.last_link_rematch[board] < 5.0:
                continue
            self.last_link_rematch[board] = now
            if board == "esp32":
                self.destroy_subscription(self.esp_raw_subscription)
                self.esp_raw_subscription = self.create_subscription(
                    String, "/robot/bridge/esp32/rx", self.on_esp_raw, ENCODER_SUB_QOS
                )
            else:
                self.destroy_subscription(self.stm_raw_subscription)
                self.stm_raw_subscription = self.create_subscription(
                    String, "/robot/bridge/stm32/rx", self.on_stm_raw, SENSOR_QOS
                )
            self.get_logger().warning(
                f"Pi vẫn nhận telemetry {board.upper()} (tuổi {pi_age:.2f}s) nhưng laptop "
                "không thấy frame mới; đã nối lại subscriber DDS, giữ nguyên trạng thái dừng an toàn."
            )

    def on_scan(self, msg: LaserScan) -> None:
        if not self.scan_input_logged:
            self.get_logger().info(
                f"First LiDAR scan received: frame={msg.header.frame_id}, "
                f"samples={len(msg.ranges)}, angle_increment={msg.angle_increment:.6f}"
            )
            self.scan_input_logged = True
        self.lidar_cm = laser_sector_clearances_cm(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, angle_offset_rad=self.lidar_yaw_offset,
        )
        now = time.monotonic()
        self.last_scan_time = now
        # ADR-150: safety sectors above use every raw scan; only SLAM/AMCL/Nav2
        # (/scan/local) skip scans that sat in the tunnel. Skipped scans do not
        # refresh last_nav_scan_time, so a sustained backlog trips the existing
        # "/scan/local stale" Nav2 stop instead of driving on old geometry.
        original_stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if self.scan_latency_gate.is_late(time.time(), original_stamp_s):
            self.late_scans_dropped += 1
            self.note_link_event(now)
            self.get_logger().warning(
                f"Bỏ scan trễ {self.scan_latency_gate.last_extra_s:.2f} s so với bình thường "
                f"(tunnel nghẽn; tổng {self.late_scans_dropped}) — không đưa vào SLAM/AMCL/Nav2.",
                throttle_duration_sec=2.0,
            )
            return
        # ROS LaserScan.header.stamp denotes acquisition of the first ray.
        # The C1 sweep arrives after its last ray, so using the most recent
        # odometry timestamp directly places the entire scan too late while
        # the robot is moving. The Pi throttle preserves time_increment when
        # decimating beams; use it to backdate the local timestamp to the scan
        # start. Keep the timestamp on the local ROS clock so the cross-host
        # Pi clock offset does not break TF lookups.
        scan_duration_s = laser_scan_duration_s(msg.time_increment, len(msg.ranges))
        # Do not gate LaserScan delivery on encoder/odometry freshness. SLAM
        # needs scans to keep arriving. Use a recent odometry clock anchor so
        # the requested transform is already in the local TF buffer.
        ros_now = self.get_clock().now().to_msg()
        fused_stamp_age_s = None
        if self.latest_fused_odom_stamp is not None:
            fused_stamp_age_s = (
                ros_now.sec - self.latest_fused_odom_stamp.sec
                + (ros_now.nanosec - self.latest_fused_odom_stamp.nanosec) / 1e9
            )
        if (
            self.latest_fused_odom_stamp is not None
            and now - self.last_fused_odom_receipt <= 0.5
            and fused_stamp_age_s is not None
            and -0.05 <= fused_stamp_age_s <= 0.4
        ):
            (
                msg.header.stamp.sec,
                msg.header.stamp.nanosec,
            ) = subtract_duration_from_stamp(
                self.latest_fused_odom_stamp.sec,
                self.latest_fused_odom_stamp.nanosec,
                scan_duration_s,
            )
        else:
            current_stamp = ros_now
            (
                msg.header.stamp.sec,
                msg.header.stamp.nanosec,
            ) = subtract_duration_from_stamp(
                current_stamp.sec, current_stamp.nanosec, scan_duration_s
            )
        # Hand SLAM and Nav2 a cleaned scan: the raw C1M1 frame still holds
        # the occasional stray return, and a mapper turns such a spike into a
        # phantom obstacle.
        msg.ranges = filter_laser_scan(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            speckle_distance_m=self.scan_speckle_distance_m,
        )
        # ADR-058: khi robot quay/chạy, mỗi tia được chụp ở một tư thế khác
        # nhau. Bù bằng gyro Z + body twist trước khi SLAM/AMCL/Nav2 thấy scan.
        # Safety sectors ở trên vẫn dùng range thô, nên fusion không đổi
        # watchdog/stop distance. Mọi lỗi đều fallback về scan gốc.
        if self.scan_deskew_enabled:
            moving = bool(self.motion.moving) or abs(self.imu_gyro_z) > 0.08 or math.hypot(
                self.body_vx, self.body_vy
            ) > 0.02
            if not moving:
                self.scan_deskew_status = {
                    "applied": False,
                    "reason": "stationary",
                    "yaw_span_rad": 0.0,
                    "translation_span_m": 0.0,
                    "valid_ratio": 1.0,
                }
            else:
                imu_age = (
                    time.monotonic() - self.last_imu_time
                    if getattr(self, "last_imu_time", 0.0)
                    else float("inf")
                )
                try:
                    if imu_age > self.scan_deskew_max_imu_age_s:
                        self.scan_deskew_status = {
                            "applied": False,
                            "reason": "imu_stale",
                            "yaw_span_rad": 0.0,
                            "translation_span_m": 0.0,
                            "valid_ratio": 1.0,
                            "imu_age_s": round(imu_age, 3),
                        }
                    else:
                        ranges, meta = deskew_scan_ranges(
                            msg.ranges,
                            msg.angle_min,
                            msg.angle_increment,
                            msg.time_increment,
                            self.imu_gyro_z,
                            self.body_vx,
                            self.body_vy,
                            msg.range_min,
                            msg.range_max,
                        )
                        meta["imu_age_s"] = round(imu_age, 3)
                        if (
                            meta.get("applied")
                            and float(meta.get("valid_ratio", 0.0)) >= self.scan_deskew_min_valid_ratio
                            and float(meta.get("yaw_span_rad", 0.0)) <= self.scan_deskew_max_yaw_span_rad
                            and float(meta.get("translation_span_m", 0.0))
                            <= self.scan_deskew_max_translation_m
                        ):
                            msg.ranges = np.asarray(ranges, dtype=np.float64).tolist()
                            self.scan_deskew_status = meta
                        else:
                            if meta.get("applied"):
                                meta["applied"] = False
                                meta["reason"] = "limits_exceeded"
                            self.scan_deskew_status = meta
                except Exception as exc:  # noqa: BLE001 — fusion không được làm chết controller
                    self.scan_deskew_status = {
                        "applied": False,
                        "reason": f"error:{type(exc).__name__}",
                        "yaw_span_rad": 0.0,
                        "translation_span_m": 0.0,
                        "valid_ratio": 1.0,
                    }
                    self.get_logger().warning(
                        f"Deskew scan lỗi, dùng scan gốc: {exc}",
                        throttle_duration_sec=5.0,
                    )
        # Temporal per-ray smoothing is valid while stationary. During motion,
        # each ray index observes a different place and blending frames smears
        # obstacle edges behind their real position.
        if self.scan_kalman_enabled and not self.motion.moving:
            msg.ranges = self.scan_kalman.update(
                msg.ranges,
                msg.range_min,
                msg.range_max,
                now=now,
                geometry=(len(msg.ranges), msg.angle_min, msg.angle_increment),
            )
        elif self.scan_kalman_enabled:
            self.scan_kalman.reset()
        # The laser frame follows the robot convention (X = nose), while the
        # C1M1 counts its angles from the rear, so the republished scan is
        # rotated by 180 deg.  The safety sectors above were computed from the
        # raw angles and keep their own 180 deg offset.
        msg.angle_min = align_scan_to_robot_frame(msg.angle_min)
        # Keep LaserScan's angular bounds consistent with the retained range
        # array. Shifting only angle_min left angle_max at the raw value
        # (-pi..pi became 0..pi), making slam_toolbox infer 181 samples while
        # the message contains 360 and reject every scan. The rotated sequence
        # legitimately spans beyond 2*pi; its increment and sample order are
        # unchanged.
        if msg.ranges:
            msg.angle_max = msg.angle_min + (len(msg.ranges) - 1) * msg.angle_increment
        self.publish_scan_when_tf_ready(msg)

    def publish_scan_when_tf_ready(self, msg: LaserScan) -> None:
        """Publish a scan only after its timestamp has a matching odom TF."""
        scan_time = Time.from_msg(msg.header.stamp)
        if self.tf_buffer.can_transform(
            "odom", msg.header.frame_id, scan_time, timeout=Duration(seconds=0.0)
        ):
            self.publish_scan_outputs(msg)
            self.last_nav_scan_time = time.monotonic()
            return
        if self.pending_tf_scans:
            self.pending_tf_scans.clear()
            self.get_logger().warning(
                "Thay scan đang chờ bằng scan mới nhất vì TF odom->laser chưa kịp.",
                throttle_duration_sec=2.0,
            )
        self.pending_tf_scans.append(msg)

    def publish_scan_outputs(self, msg: LaserScan) -> None:
        """Publish the SLAM scan and a range-colored RViz-only copy.

        The odom transform has already been checked at this exact scan stamp
        before this method is called. Publishing the display copy in odom
        lets RViz show LiDAR immediately at app startup; the same message can
        also be transformed into map after SLAM/AMCL establishes map->odom.
        """
        self.local_scan_pub.publish(msg)
        if not self.nav_scan_logged:
            self.nav_scan_logged = True
            self.get_logger().info(
                "Đã phát /scan/local: TF odom→laser hợp lệ tại timestamp scan; "
                "local costmap/collision monitor có thể dùng dữ liệu."
            )
        visual_msg = copy.deepcopy(msg)
        # RViz uses this copy only for rendering. The navigation scan above
        # keeps the acquisition/start-of-sweep stamp required by SLAM and
        # costmaps. A C1 sweep can take hundreds of milliseconds, and DDS may
        # deliver its old first-ray stamp to RViz before the matching TF sample
        # reaches RViz's independent buffer. Stamp the visual copy at the
        # newest recent EKF odometry sample so the display can resolve
        # odom->laser immediately without changing navigation timing.
        # Never stamp the RViz-only copy with wall-clock "now": the latest
        # odom TF is naturally one or two controller periods behind, which
        # makes RViz ask for a transform in the future and visibly lag/drop
        # scans. Keep a 200 ms margin inside the already-published TF history;
        # the latest runtime log showed RViz's TF buffer could still trail a
        # 100 ms backdate by about one 20 Hz EKF period. This copy is only for
        # rendering; the navigation scan timestamp below remains unchanged.
        if (
            self.latest_fused_odom_stamp is not None
            and time.monotonic() - self.last_fused_odom_receipt <= 0.75
        ):
            stamp_ns = (
                self.latest_fused_odom_stamp.sec * 1_000_000_000
                + self.latest_fused_odom_stamp.nanosec
                - 200_000_000
            )
            if stamp_ns > 0:
                visual_msg.header.stamp.sec, visual_msg.header.stamp.nanosec = divmod(
                    stamp_ns, 1_000_000_000
                )
        # If fused odometry is temporarily stale, keep the original scan stamp:
        # publish_scan_outputs() is called only after that exact TF was verified.
        visual_msg.intensities = [
            float(value) if math.isfinite(value) else 0.0
            for value in visual_msg.ranges
        ]
        self.visual_scan_pub.publish(visual_msg)
        self.visual_scan_wait_logged = False

    def publish_tf_ready_scans(self) -> None:
        """Publish the newest pending scan as soon as its EKF transform exists."""
        while self.pending_tf_scans:
            msg = self.pending_tf_scans[0]
            scan_time = Time.from_msg(msg.header.stamp)
            age_s = (self.get_clock().now() - scan_time).nanoseconds / 1e9
            if age_s > 0.5:
                self.pending_tf_scans.popleft()
                self.get_logger().warning(
                    "Bỏ scan LiDAR cũ hơn 0,5 giây vì TF chưa sẵn sàng.",
                    throttle_duration_sec=2.0,
                )
                continue
            if not self.tf_buffer.can_transform(
                "odom", msg.header.frame_id, scan_time, timeout=Duration(seconds=0.0)
            ):
                return
            self.pending_tf_scans.popleft()
            self.publish_scan_outputs(msg)
            self.last_nav_scan_time = time.monotonic()

    def on_map(self, msg: OccupancyGrid) -> None:
        width, height = int(msg.info.width), int(msg.info.height)
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            return
        map_frame = msg.header.frame_id or "map"
        resolution = float(msg.info.resolution)
        origin = msg.info.origin.position
        origin_q = msg.info.origin.orientation
        origin_yaw = math.atan2(
            2.0 * (origin_q.w * origin_q.z + origin_q.x * origin_q.y),
            1.0 - 2.0 * (origin_q.y * origin_q.y + origin_q.z * origin_q.z),
        )
        cos_origin, sin_origin = math.cos(origin_yaw), math.sin(origin_yaw)
        render_mesh = getattr(self, "costmap_render", "") == "mesh"
        if render_mesh and self.map_render_logged:
            # ADR-045: map SLAM tới 1–4 Hz; chế độ mesh (costmap_visualizer vẽ) và đã log xong ⇒ không đụng tới từng ô
            # (vòng Python trên 1M ô từng chặn executor điều khiển ~20–80 ms mỗi lần).
            return
        known_count = int(np.count_nonzero(np.frombuffer(msg.data, dtype=np.int8) >= 0))
        if known_count == 0 and not self.empty_map_logged:
            self.get_logger().warning(
                f"SLAM published an empty occupancy grid ({width}x{height}); "
                "checking /scan/local and laser-to-odom TF."
            )
            self.empty_map_logged = True
        elif known_count > 0 and not self.map_render_logged:
            self.get_logger().info(
                f"First SLAM map received: frame={map_frame}, size={width}x{height}, "
                f"known_cells={known_count}"
            )
            self.map_render_logged = True
        if getattr(self, "costmap_render", "") == "mesh":
            # ADR-026: node costmap_visualizer vẽ nền map trơn (/map/visual_mesh); không dựng CUBE_LIST ở node điều khiển.
            return
        # CUBE_LIST uses one batched RViz object per class. Reusing the same
        # namespace/id replaces the prior complete map rather than retaining
        # old snapshots as separate point clouds. Bound rendering work for
        # exceptionally large maps; ordinary indoor maps keep native cells.
        stride = max(1, math.ceil(math.sqrt(known_count / 180000.0)))
        cell_size = resolution * stride
        markers = MarkerArray()
        occupied = Marker()
        free = Marker()
        for marker, marker_id in ((free, 0), (occupied, 1)):
            marker.header.frame_id = map_frame
            marker.header.stamp = msg.header.stamp
            marker.ns = "slam_occupancy"
            marker.id = marker_id
            marker.type = Marker.CUBE_LIST
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = cell_size
            marker.scale.y = cell_size
            marker.scale.z = 0.008
            marker.color.a = 1.0
            markers.markers.append(marker)

        for row in range(0, height, stride):
            row_offset = row * width
            local_y = (row + 0.5 * stride) * resolution
            for column in range(0, width, stride):
                value = int(msg.data[row_offset + column])
                if value < 0:
                    continue
                local_x = (column + 0.5 * stride) * resolution
                point = Point()
                point.x = origin.x + cos_origin * local_x - sin_origin * local_y
                point.y = origin.y + sin_origin * local_x + cos_origin * local_y
                point.z = -0.01
                if value >= 65:
                    occupied.points.append(point)
                    occupied.colors.append(ColorRGBA(r=0.02, g=0.02, b=0.02, a=1.0))
                else:
                    free.points.append(point)
                    shade = max(155, 218 - round(value * 0.55)) / 255.0
                    free.colors.append(ColorRGBA(r=shade, g=shade, b=shade, a=1.0))
        self.map_markers_pub.publish(markers)

    def on_global_costmap(self, msg: OccupancyGrid) -> None:
        self.latest_global_costmap = msg
        self.last_global_costmap_receipt = time.monotonic()
        if self.costmap_visualization_enabled:
            self._publish_costmap_cloud(msg, self.global_costmap_cloud_pub)
            if self._costmap_visibility_pending:
                self._costmap_visibility_pending = False
                self._publish_costmap_visibility_status(True, ready=True)

    def on_local_costmap(self, msg: OccupancyGrid) -> None:
        self.latest_local_costmap = msg
        self.last_local_costmap_receipt = time.monotonic()
        if self.costmap_visualization_enabled:
            self._publish_costmap_cloud(msg, self.local_costmap_cloud_pub)
            if self._costmap_visibility_pending:
                self._costmap_visibility_pending = False
                self._publish_costmap_visibility_status(True, ready=True)

    def on_costmap_visibility(self, msg: String) -> None:
        visible = msg.data.strip().lower() == "show"
        now = time.monotonic()
        global_fresh = (
            self.latest_global_costmap is not None
            and now - self.last_global_costmap_receipt < 2.5
        )
        local_fresh = (
            self.latest_local_costmap is not None
            and now - self.last_local_costmap_receipt < 2.5
        )
        ready = global_fresh or local_fresh
        if visible == self.costmap_visualization_enabled:
            self._publish_costmap_visibility_status(visible, ready=ready)
            return
        self.costmap_visualization_enabled = visible
        if visible:
            # Visibility is a display setting, not a promise that Nav2 is
            # publishing costmaps. A stopped Nav2 stack should not leave the
            # dashboard waiting for a costmap that cannot arrive.
            self._costmap_visibility_pending = not ready
            if global_fresh:
                self._publish_costmap_cloud(
                    self.latest_global_costmap, self.global_costmap_cloud_pub
                )
            else:
                self.latest_global_costmap = None
                self._publish_empty_costmap_cloud(self.global_costmap_cloud_pub)
            if local_fresh:
                self._publish_costmap_cloud(
                    self.latest_local_costmap, self.local_costmap_cloud_pub
                )
            else:
                self.latest_local_costmap = None
                self._publish_empty_costmap_cloud(self.local_costmap_cloud_pub)
            if not ready:
                self.get_logger().warning(
                    "Đã bật yêu cầu hiển thị costmap nhưng Nav2 chưa publish "
                    "/global_costmap/costmap hoặc /local_costmap/costmap; "
                    "kiểm tra lifecycle /controller_server và /planner_server."
                )
            else:
                self.get_logger().info({
                    "mesh": "Đã bật costmap trong RViz (node costmap_visualizer vẽ texture/lưới).",
                    "cloud": "Đã bật cloud costmap hiển thị trong RViz hiện tại.",
                    "grid": "Đã bật costmap trong RViz (display Map gốc).",
                }.get(self.costmap_render, "Đã bật costmap trong RViz."))
        else:
            self._costmap_visibility_pending = False
            self._publish_empty_costmap_cloud(self.global_costmap_cloud_pub)
            self._publish_empty_costmap_cloud(self.local_costmap_cloud_pub)
            # Do not retain an old Nav2 snapshot: a later SLAM session must
            # not replay its inflation/obstacle cells over the occupancy map.
            self.latest_global_costmap = None
            self.latest_local_costmap = None
            self.latest_global_costmap_cloud = None
            self.latest_local_costmap_cloud = None
            self.last_global_costmap_receipt = 0.0
            self.last_local_costmap_receipt = 0.0
            self.get_logger().info(
                "Đã ẩn cloud costmap khỏi RViz; costmap Nav2 vẫn chạy bình thường."
            )
        self._publish_costmap_visibility_status(visible, ready=ready)

    def _publish_costmap_visibility_status(self, visible: bool, ready: bool = True) -> None:
        status = String()
        if visible and not ready:
            status.data = "show_pending"
        else:
            status.data = "show" if visible else "hide"
        self.costmap_visibility_status_pub.publish(status)

    # Đánh dấu "đã relay lưới, không có cloud" cho heartbeat (ADR-023).
    _GRID_ONLY = object()

    def _grid_publisher_for(self, cloud_publisher):
        return (self.global_costmap_grid_pub if cloud_publisher is self.global_costmap_cloud_pub
                else self.local_costmap_grid_pub)

    def _publish_empty_costmap_grid(self, cloud_publisher) -> None:
        """Lưới 1×1 giá trị 0 (trong suốt với Color Scheme costmap) để xoá lớp costmap trong RViz."""
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = 0.05
        grid.info.width = 1
        grid.info.height = 1
        grid.info.origin.orientation.w = 1.0
        grid.data = [0]
        self._grid_publisher_for(cloud_publisher).publish(grid)

    def _publish_empty_costmap_cloud(self, publisher) -> None:
        self._publish_empty_costmap_grid(publisher)
        cloud = PointCloud2()
        cloud.header.frame_id = "map"
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.height = 1
        cloud.width = 0
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.point_step = 16
        cloud.row_step = 0
        cloud.is_dense = True
        publisher.publish(cloud)

    def _publish_costmap_cloud(self, msg: OccupancyGrid, publisher) -> None:
        """Relay costmap cho display Map của RViz; cloud (dự phòng) chỉ khi costmap_cloud_enabled.

        Visualization-only: Nav2 vẫn dùng costmap gốc. ADR-023: cloud dựng bằng numpy, đủ độ phân
        giải (trước: lặp Python + lấy mẫu thưa ⇒ lốm đốm, tốn CPU của node điều khiển).
        """
        width, height = int(msg.info.width), int(msg.info.height)
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            return
        now = time.monotonic()
        if not self.costmap_cloud_enabled:
            # Chỉ MỘT loại lớp vẽ: grid cho display Map gốc (GPU); mesh do node costmap_visualizer vẽ.
            if self.costmap_render == "grid":
                self._grid_publisher_for(publisher).publish(msg)
            if publisher is self.global_costmap_cloud_pub:
                self.latest_global_costmap_cloud = self._GRID_ONLY
                self.last_global_costmap_cloud_publish = now
            else:
                self.latest_local_costmap_cloud = self._GRID_ONLY
                self.last_local_costmap_cloud_publish = now
            return
        resolution = float(msg.info.resolution)
        origin = msg.info.origin.position
        q = msg.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        payload = costmap_cloud_payload(msg.data, width, height, resolution, origin.x, origin.y, yaw)
        cloud = PointCloud2()
        cloud.header.frame_id = msg.header.frame_id or "map"
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.height = 1
        cloud.width = len(payload) // 16
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 16
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = bytes(payload)
        now = time.monotonic()
        if publisher is self.global_costmap_cloud_pub:
            self.latest_global_costmap_cloud = cloud
            self.last_global_costmap_cloud_publish = now
        elif publisher is self.local_costmap_cloud_pub:
            self.latest_local_costmap_cloud = cloud
            self.last_local_costmap_cloud_publish = now
        publisher.publish(cloud)

    def refresh_costmap_visual_clouds(self) -> None:
        """Heartbeat fresh snapshots, then clear clouds when Nav2 stops."""
        if not self.costmap_visualization_enabled:
            return
        now = time.monotonic()
        # Nav2 global costmap publishes at 1 Hz and local at 2 Hz. Allow a
        # short scheduling/tunnel gap, but never keep an old snapshot alive
        # indefinitely after navigation stops or its publisher disappears.
        stale_after_s = 2.5
        for attr, msg_attr, receipt_attr, publisher_attr, last_attr in (
            (
                "latest_global_costmap_cloud", "latest_global_costmap",
                "last_global_costmap_receipt", "global_costmap_cloud_pub",
                "last_global_costmap_cloud_publish",
            ),
            (
                "latest_local_costmap_cloud", "latest_local_costmap",
                "last_local_costmap_receipt", "local_costmap_cloud_pub",
                "last_local_costmap_cloud_publish",
            ),
        ):
            cloud = getattr(self, attr)
            if cloud is None:
                continue
            publisher = getattr(self, publisher_attr)
            if now - getattr(self, receipt_attr) >= stale_after_s:
                # Send an empty transient-local snapshot so current and future
                # RViz subscribers discard the last Nav2 layer immediately.
                self._publish_empty_costmap_cloud(publisher)
                setattr(self, attr, None)
                setattr(self, msg_attr, None)
                setattr(self, receipt_attr, 0.0)
                setattr(self, last_attr, now)
                continue
            if cloud is self._GRID_ONLY:
                continue  # display Map giữ lưới transient-local, không cần heartbeat
            if publisher.get_subscription_count() == 0:
                continue
            if now - getattr(self, last_attr) < 0.20:
                continue
            cloud.header.stamp = self.get_clock().now().to_msg()
            publisher.publish(cloud)
            setattr(self, last_attr, now)

    def update_encoder_polarity(self, raw_rpm: list) -> None:
        """Learn encoder wiring signs from sustained STM32 wheel targets."""
        now = time.monotonic()
        for index, (measured, target) in enumerate(zip(raw_rpm, self.target_rpm)):
            if self.encoder_polarity_locked[index]:
                continue
            if abs(measured) < 3.0 or abs(target) < 20.0:
                self.encoder_polarity_votes[index] = 0
                continue
            target_sign = 1 if target > 0 else -1
            if target_sign != self.encoder_target_sign[index]:
                self.encoder_target_sign[index] = target_sign
                self.encoder_target_since[index] = now
                self.encoder_polarity_votes[index] = 0
                continue
            # Ignore wheel inertia immediately after changing direction.
            if now - self.encoder_target_since[index] < 0.30:
                continue
            candidate = 1 if measured * target > 0 else -1
            self.encoder_polarity_votes[index] += candidate
            self.encoder_polarity_votes[index] = max(-12, min(12, self.encoder_polarity_votes[index]))
            if abs(self.encoder_polarity_votes[index]) >= 8:
                learned = 1 if self.encoder_polarity_votes[index] > 0 else -1
                changed = learned != self.encoder_polarity[index]
                self.encoder_polarity[index] = learned
                self.encoder_polarity_locked[index] = True
                # Rebase absolute encoder distances to avoid a pose jump when
                # a newly learned sign is applied.
                if changed:
                    self.last_encoder_counts = None
                    self.publish_encoder_polarity()
                self.get_logger().info(
                    f"Đã khóa chiều encoder bánh {index}: {learned:+d}; "
                    f"toàn bộ={self.encoder_polarity}"
                )
        if all(self.encoder_polarity_locked):
            self._maybe_enable_closed_loop()

    def publish_encoder_polarity(self) -> None:
        """Push the learned encoder signs to the Pi's local RPM4 relay."""
        self.pi_tx.publish(
            String(data="ENCPOL4," + ",".join(map(str, self.encoder_polarity)))
        )

    def _maybe_enable_closed_loop(self) -> None:
        """Close the wheel-speed loop once every encoder sign is confirmed.

        The STM32's cross-coupling control balances relative wheel-speed
        error, but it only runs while ``pidEnabled`` is set and the RPM
        feedback is fresh.  Encoder polarity is the documented safety gate
        for that switch ("Bật PID sau khi đã xác nhận đúng chiều encoder"),
        so once all four signs are learned the loop can close automatically
        instead of waiting for a dashboard click.  PID gains stay whatever
        the operator configured (zero gains simply leave CCC in charge).
        """
        if self.auto_pid_applied or not self.auto_pid_enabled or self.manual_loop_override:
            return
        self.auto_pid_applied = True
        if self.pid_enabled:
            return
        self.pid_enabled = True
        self.send_stm("PIDEN,1")
        # PIDEN resets the STM32's control kind to ANGLE_PWM (commandPWM=0);
        # replay the active wheel command so a mid-drive activation does not
        # stall the wheels for one control period.
        vx, vy, wz, mode = self.last_wheel_command
        if any(abs(value) > 1e-6 for value in (vx, vy, wz)):
            self.command_wheel_rpm(vx, vy, wz, mode)
        self.get_logger().info(
            "Đã khóa đủ chiều encoder FL/FR/RL/RR - tự bật PID/CCC để cân tốc độ "
            "từng bánh (auto_pid_on_polarity_lock)."
        )

    def learn_wheel_trim(self) -> None:
        """Nudge per-wheel PWM trim when the encoders show sustained spread.

        Gated on locked polarity (otherwise the measured signs lie), a fresh
        non-gated twist (a lifted chassis spins the wheels freely and would
        teach negative trims), and a common-magnitude command - see
        WheelTrimLearner for why diagonals are ignored.
        """
        if not self.auto_wheel_trim_enabled or self.measured_rpm is None:
            return
        if not all(self.encoder_polarity_locked):
            return
        if self.motion.gated:
            return
        if self.wheel_trim is not None:
            # A calibrated trim is in charge.  Letting the auto-learner move
            # it as well would have two sources writing the same STM32
            # registers, and the measured speed would drift between the two
            # values from one heartbeat to the next.
            return
        updated = self.trim_learner.update(
            self.target_rpm, self.measured_rpm, time.monotonic()
        )
        if updated is None:
            return
        self.sync_trim(persist=True)
        self.get_logger().info(
            "Tự calibration PWM trim FL/FR/RL/RR="
            + "/".join(map(str, updated))
            + " (chênh lệch encoder tương đối="
            + "/".join(f"{value:+.0%}" for value in self.trim_learner.relative_error)
            + ")",
            throttle_duration_sec=10.0,
        )

    def _stm_gains_out_of_sync(self) -> bool:
        """True when the STM32's live PID gains differ from the desired config.

        The telemetry echoes pid_kp/ki/kd every frame, so a restart that
        zeroed the gains (or a dashboard edit that changed the desired ones)
        is detected here — and steady state stays steady, so the firmware
        PID integral is never reset mid-drive.
        """
        seen = self.stm_telemetry_gains
        if not seen:
            return False  # no frame yet; resync_stm32() covers (re)connects
        for wheel, gains in self.wheel_pid.items():
            live = seen.get(str(wheel).upper())
            if live is None:
                return False
            desired = (float(gains[0]), float(gains[1]), float(gains[2]))
            if any(abs(a - b) > 1e-3 for a, b in zip(live, desired)):
                return True
        return False

    def _queue_pidw_reset(self) -> None:
        """Stage per-wheel PIDW pushes (they reset the STM32's integral).

        Used only on (re)connect to restore the desired gains. Firmware now
        clears each wheel's integral when its target reaches zero, so no PIDW
        traffic is needed during ordinary MANUAL stop/start transitions.
        """
        self._pidw_queue = [
            "PIDW,{},{:.5f},{:.5f},{:.5f}".format(
                wheel, float(gains[0]), float(gains[1]), float(gains[2])
            )
            for wheel, gains in self.wheel_pid.items()
            if str(wheel).upper() in ("FL", "FR", "RL", "RR")
        ]
        self._pidw_next_at = 0.0

    def _flush_pidw_queue(self) -> None:
        """Send one staged PIDW per 120 ms; rapid frames get dropped."""
        if not self._pidw_queue:
            return
        now = time.monotonic()
        if now < self._pidw_next_at:
            return
        self.send_stm(self._pidw_queue.pop(0))
        self._pidw_next_at = now + 0.12

    def sync_wheel_pid(self, persist: bool = False) -> None:
        """Push the per-wheel speed PID and the PWM trims to the STM32.

        The STM32 keeps the gains only in RAM, so a gateway restart would
        leave the chassis without speed regulation.  Sending them with the
        heartbeat keeps the calibration in place for the whole session.
        """
        for wheel, gains in self.wheel_pid.items():
            kp, ki, kd = gains
            self.send_stm(
                "PIDW,{},{:.5f},{:.5f},{:.5f}".format(wheel.upper(), kp, ki, kd)
            )
        if self.wheel_trim is not None:
            self.send_stm("TRIM," + ",".join(map(str, self.wheel_trim)))
        if persist and self.wheel_trim is not None:
            self.wheel_pid, self.wheel_trim = save_wheel_pid(
                self.wheel_pid, self.wheel_trim, self.wheel_pid_file
            )

    def sync_trim(self, persist: bool = False) -> None:
        """Send the wheel trim to the STM32.

        The trim stored together with the speed-PID gains is the
        calibrated one and wins: the auto-learner only refines the wheels
        while no calibrated trim exists, otherwise the two would fight over
        the same STM32 registers and the measured speeds would drift
        between the two values.
        """
        if self.wheel_trim is not None:
            self.send_stm("TRIM," + ",".join(map(str, self.wheel_trim)))
        else:
            self.send_stm("TRIM," + ",".join(map(str, self.trim_learner.trim)))
        self.last_trim_sync = time.monotonic()
        if persist:
            try:
                save_wheel_trim(self.trim_learner.trim, self.trim_file)
            except OSError as exc:
                self.get_logger().warning(f"Không lưu được wheel trim: {exc}")

    def resync_stm32(self) -> None:
        """Re-apply laptop-owned loop settings after the STM32 (re)connects.

        The Pi sends PIDEN,0 and clears the trims when it (re)initialises the
        STM32, so anything this controller owns must be pushed again on the
        first status frame that reports the link back up.
        """
        self.sync_trim()
        self._queue_pidw_reset()
        if self.pid_enabled:
            self.send_stm("PIDEN,1")
            vx, vy, wz, mode = self.last_wheel_command
            if any(abs(value) > 1e-6 for value in (vx, vy, wz)):
                self.command_wheel_rpm(vx, vy, wz, mode)

    def publish_motion(self, data: Dict, rpm_values: list) -> None:
        try:
            rpm = [float(value) for value in rpm_values]
            wheel_deg = [float(value) for value in require_vector(data, "wheel_deg", 4)]
            encoder_counts = [int(value) for value in require_vector(data, "encoder_count", 4)]
        except (TypeError, ValueError, ProtocolError):
            return
        sample_metadata = {
            key: data[key]
            for key in ("encoder_sample_seq", "encoder_sample_ms", "bridge_seq")
            if key in data
        }
        sample_dt = encoder_sample_interval(
            self.last_encoder_sample_metadata,
            sample_metadata,
            self.encoder_sample_period_s,
        )
        was_stale = self.encoder_stale_active
        self.encoder_timing_valid = sample_dt is not None
        # The first frame after a timeout establishes a fresh count baseline;
        # the outage duration is never interpreted as one encoder sample.
        if self.encoder_stale_active:
            self.last_encoder_counts = None
            self.last_odom_time = None
            self.wheel_rad_s = [0.0, 0.0, 0.0, 0.0]
            self.encoder_stale_active = False
        wheel_deg = [value * sign for value, sign in zip(wheel_deg, self.encoder_polarity)]
        encoder_counts = [value * sign for value, sign in zip(encoder_counts, self.encoder_polarity)]
        stamp = self.get_clock().now().to_msg()
        self.latest_odom_stamp = stamp
        joint = JointState()
        joint.header.stamp = stamp
        joint.name = ["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"]
        joint.position = [value * math.pi / 180.0 for value in wheel_deg]
        # The ESP32's own "rpm" field is low by ~34 % because it divides the
        # count delta by the 50 ms encoder period while the loop that
        # refreshes the counters actually takes ~67 ms (the ultrasonic
        # read blocks).  The wheel speed for the joint states is therefore
        # derived from the counters themselves, like the odometry twist.
        joint.velocity = list(self.wheel_rad_s)
        self.joint_pub.publish(joint)
        now = time.monotonic()
        vx = vy = wz = 0.0
        odom_dt = 0.0
        if not self.encoder_timing_valid:
            # Firmware clock/sequence reset or an implausible sample gap:
            # establish a new baseline without interpreting it as motion.
            if not was_stale and self._encoder_motion_evidence():
                self.encoder_motion_gap_count += 1
            self.last_encoder_counts = encoder_counts
            self.last_odom_time = now
            self.wheel_rad_s = [0.0, 0.0, 0.0, 0.0]
        elif self.last_odom_time is not None and self.last_encoder_counts is not None:
            # Use the ESP32 sample clock/sequence rather than laptop arrival
            # times. Frames can arrive in bursts over Wi-Fi, and cumulative
            # counts may span multiple samples; sample_dt accounts for that
            # interval so delayed packets do not inflate the measured speed.
            dt = sample_dt
            counts_changed = encoder_counts != self.last_encoder_counts
            if counts_changed and dt is not None:
                delta_counts = [
                    value - previous
                    for value, previous in zip(encoder_counts, self.last_encoder_counts)
                ]
                # Measured ticks (x1 effective CPR) -> per-wheel angular rate
                # (rad/s), then wheel-ground linear speed (m/s).  A
                # discontinuity caused by an MCU reset/reconnect is bounded
                # (<=0.5 m in one frame) and the twist is rebased to zero so
                # the pose cannot jump.
                self.wheel_rad_s = [
                    (delta / cpr) * 2.0 * math.pi / dt
                    for delta, cpr in zip(delta_counts, self.vehicle.encoder_counts_per_wheel_rev)
                ]
                wheel_speeds = [rad_s * self.vehicle.wheel_radius_m for rad_s in self.wheel_rad_s]
                wheel_distances = [speed * dt for speed in wheel_speeds]
                if max(abs(value) for value in wheel_distances) <= 0.50:
                    vx, vy, wz = wheel_mps_to_body(
                        wheel_speeds, self.vehicle.wheelbase_m, self.vehicle.track_width_m
                    )
                    odom_dt = dt
            elif not counts_changed:
                self.wheel_rad_s = [0.0, 0.0, 0.0, 0.0]
        # Cross-check the encoder twist against the Madgwick-filtered IMU: if
        # the wheels report motion while the chassis is provably still (lifted
        # or slipping), gate the twist before it reaches the EKF so the map
        # pose does not advance.  Joint states above still show the wheels spin.
        imu_available = (
            self.last_imu_time > 0.0
            and now - self.last_imu_time <= self.motion_guard_imu_timeout_s
        )
        self.motion = self.motion_validator.update(
            now=now,
            mode=self.mode,
            vx=vx,
            vy=vy,
            wz=wz,
            imu_dynamic_accel=self.last_imu_dynamic_accel,
            imu_gyro_z=self.imu_gyro_z,
            imu_available=imu_available,
        )
        if self.motion.gated:
            vx, vy, wz = 0.0, 0.0, 0.0
        # Integrate the same accepted twist that is published to the EKF.
        # Previously the debug/raw pose advanced before the lifted-wheel
        # motion guard zeroed the twist, making the robot appear to move while
        # stationary even though encoder motion was rejected downstream.
        if odom_dt > 0.0:
            yaw_mid = self.odom_yaw + 0.5 * wz * odom_dt
            self.odom_x += (vx * math.cos(yaw_mid) - vy * math.sin(yaw_mid)) * odom_dt
            self.odom_y += (vx * math.sin(yaw_mid) + vy * math.cos(yaw_mid)) * odom_dt
            self.odom_yaw += wz * odom_dt
        self.body_vx, self.body_vy, self.body_wz = vx, vy, wz
        self.last_encoder_counts = encoder_counts
        self.last_encoder_sample_metadata = sample_metadata
        self.last_odom_time = now
        self.last_odom_output_time = now
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_footprint"
        # Raw wheel-only pose (integrated above) + body twist. robot_localization
        # fuses vx/vy and wz twist, but none of this message's integrated pose;
        # that avoids fusing duplicate encoder pose and rate information.
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        half_yaw = 0.5 * self.odom_yaw
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.pose.orientation.w = math.cos(half_yaw)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = vx, vy, wz
        # x/y/yaw drift without an absolute reference; z/roll/pitch unused (2D).
        odom.pose.covariance[0] = odom.pose.covariance[7] = odom.pose.covariance[35] = 0.5
        odom.pose.covariance[14] = odom.pose.covariance[21] = odom.pose.covariance[28] = 1.0e6
        # Encoder vx/vy are measured at the calibrated sample period. Encoder
        # wz also uses the measured 180-degree yaw kinematic scale. Its variance
        # is deliberately above the IMU floor to retain gyro short-term smoothness.
        odom.twist.covariance[0] = 0.04
        odom.twist.covariance[7] = 0.04
        odom.twist.covariance[14] = 1.0e6
        odom.twist.covariance[21] = 1.0e6
        odom.twist.covariance[28] = 1.0e6
        odom.twist.covariance[35] = max(
            1.0e-7,
            float(self.get_parameter("encoder_yaw_rate_variance").value),
        )
        self.odom_raw_pub.publish(odom)

    def publish_initial_frame(self) -> None:
        """Publish a zero-velocity odometry heartbeat while encoder data is stale."""
        now = time.monotonic()
        if self.last_esp_time > 0.0 and now - self.last_esp_time <= self.encoder_fresh_timeout_s:
            return
        if not self.encoder_stale_active:
            # A telemetry pause while stationary does not corrupt SLAM. Mark
            # the mapping session degraded only if motion was in progress
            # when the encoder stream disappeared.
            if self._encoder_motion_evidence():
                self.encoder_motion_gap_count += 1
            self.last_encoder_counts = None
            self.last_odom_time = None
            self.wheel_rad_s = [0.0, 0.0, 0.0, 0.0]
            self.body_vx = self.body_vy = self.body_wz = 0.0
            self.motion_validator.reset()
            self.encoder_stale_active = True
            self.note_link_event(now)
            self.get_logger().warning(
                "ESP32 encoder telemetry stale; publishing zero wheel odometry and holding IMU yaw."
            )
        stamp = self.get_clock().now().to_msg()
        self.latest_odom_stamp = stamp
        self.last_odom_output_time = now

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_footprint"
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = math.sin(0.5 * self.odom_yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * self.odom_yaw)
        for index in (0, 7, 14, 21, 28, 35):
            odom.pose.covariance[index] = 1.0e6
        for index in (0, 7, 14, 21, 28, 35):
            odom.twist.covariance[index] = 1.0e6
        # Zero velocity is an explicit measurement after the encoder heartbeat
        # expires, so the EKF cannot keep predicting old motion indefinitely.
        odom.twist.covariance[0] = 0.04
        odom.twist.covariance[7] = 0.04
        odom.twist.covariance[35] = 0.04
        self.odom_raw_pub.publish(odom)

    def _encoder_motion_evidence(self) -> bool:
        """Whether a telemetry outage overlaps commanded/measured motion."""
        speed = math.hypot(self.body_vx, self.body_vy)
        commanded = self.last_wheel_command[:3]
        measured = self.measured_rpm or []
        return (
            speed > 0.025
            or abs(self.body_wz) > 0.05
            or self.motion.moving
            or any(abs(value) > 0.02 for value in commanded)
            or (measured and max(abs(value) for value in measured) > 3.0)
        )

    def publish_ranges(self, data: Dict) -> None:
        values = data.get("sensor_cm")
        if not isinstance(values, list) or len(values) != 4:
            return
        stamp = self.get_clock().now().to_msg()
        for index, value in enumerate(values):
            if value is None:
                continue
            msg = Range()
            msg.header.stamp, msg.header.frame_id = stamp, self.SENSOR_FRAMES[index]
            msg.radiation_type, msg.field_of_view = Range.ULTRASOUND, 0.35
            msg.min_range, msg.max_range, msg.range = 0.02, 3.0, float(value) / 100.0
            self.range_pubs[index].publish(msg)

    def sensor(self, index: int) -> Optional[float]:
        values = self.esp_data.get("sensor_cm", [])
        if index >= len(values) or values[index] is None:
            return None
        return float(values[index])

    def ultrasonic_distances(self):
        return tuple(self.sensor(index) for index in range(4))

    def fused_distances(self, now: Optional[float] = None):
        current = time.monotonic() if now is None else now
        lidar = self.lidar_cm if current - self.last_scan_time <= 0.35 else (None, None, None, None)
        return fuse_clearances_cm(self.ultrasonic_distances(), lidar)

    def brake_pwm(self, distance: float, index: int) -> int:
        if distance <= self.stop_cm[index]:
            return 0
        if distance >= self.brake_cm[index]:
            return self.auto_pwm
        ratio = (distance - self.stop_cm[index]) / (self.brake_cm[index] - self.stop_cm[index])
        return round(self.auto_min_pwm + (self.auto_pwm - self.auto_min_pwm) * ratio)

    def set_auto_motion(self, angle: float, pwm: int, reason: str) -> None:
        requested = clamp_pwm(pwm)
        self.auto_angle = angle
        self.auto_output_pwm = requested
        self.auto_reason = reason
        command = ("move", round(float(angle) % 360.0, 1), self.auto_output_pwm)
        now = time.monotonic()
        # Send changes immediately, then refresh at 10 Hz for the ESP32 interlock.
        if command != self.last_auto_command or now - self.last_auto_send_time >= 0.10:
            vx, vy = angle_pwm_to_twist(
                angle, self.auto_output_pwm, self.vehicle.max_wheel_speed_mps
            )
            self.command_wheel_rpm(vx, vy, 0.0, "AUTO")
            self.send_esp(f"MOTION_HINT,{angle:g},{self.auto_output_pwm},0")
            self.last_auto_command = command
            self.last_auto_send_time = now

    def set_auto_rotation(self, direction: float, pwm: int, reason: str) -> None:
        """Rotate in place after reversing away from a dead end."""
        requested = clamp_pwm(max(PWM_MIN, int(pwm)))
        maximum_wz = self.vehicle.max_wheel_speed_mps / max(
            1e-6, (self.vehicle.wheelbase_m + self.vehicle.track_width_m) / 2.0
        )
        angular = (1.0 if direction >= 0 else -1.0) * maximum_wz * pwm_fraction(requested)
        self.auto_angle = 0.0
        self.auto_output_pwm = requested
        self.auto_reason = reason
        command = ("rotate", round(angular, 3), requested)
        now = time.monotonic()
        if command != self.last_auto_command or now - self.last_auto_send_time >= 0.10:
            self.command_wheel_rpm(0.0, 0.0, angular, "AUTO")
            self.send_esp(f"MOTION_HINT,0,{requested},{angular:g}")
            self.last_auto_command = command
            self.last_auto_send_time = now

    def wheels_stopped(self) -> bool:
        return self.measured_rpm is not None and max(abs(value) for value in self.measured_rpm) <= 5.0

    def begin_stopping(self, now: float, reason: str = "OBSTACLE_STOP") -> None:
        self.set_auto_motion(0, 0, reason)
        self.auto_state = "STOPPING"
        self.auto_deadline = now + 0.35

    def start_scan(self, now: float) -> None:
        self.set_auto_motion(0, 0, "SCANNING_LEFT")
        self.scan_left = self.scan_right = None
        left_inner = min(180, self.servo_center + 10)
        self.send_esp(f"SERVO_POS,{random.randint(min(left_inner, self.servo_left), max(left_inner, self.servo_left))}")
        self.auto_state, self.auto_deadline = "WAIT_LEFT", now + 0.22

    def autonomous_tick(self, now: float) -> None:
        if now - self.last_esp_time > 0.8:
            self.set_auto_motion(0, 0, "ESP32_TELEMETRY_TIMEOUT")
            return
        ultrasonic = self.ultrasonic_distances()
        front, left, right, rear = self.fused_distances(now)
        distances = (front, left, right, rear)
        if self.auto_state == "REVERSE_ESCAPE":
            if rear is None or rear <= self.stop_cm[3]:
                self.set_auto_motion(0, 0, "REAR_BLOCKED")
                self.auto_state = "BLOCKED"
                return
            front_ultrasonic = ultrasonic[0]
            front_gain = (
                front_ultrasonic is not None
                and self.reverse_start_front is not None
                and front_ultrasonic >= self.reverse_start_front + 12.0
            )
            front_clear = front_ultrasonic is not None and front_ultrasonic >= self.brake_cm[0]
            if now < self.auto_deadline and not (front_gain and front_clear):
                self.set_auto_motion(180, self.auto_reverse_pwm, "DEAD_END_REVERSE")
                return
            self.set_auto_motion(0, 0, "REVERSE_CLEARANCE_REACHED")
            self.auto_state, self.auto_deadline = "TURN_ESCAPE", now + 0.75
        if self.auto_state == "TURN_ESCAPE":
            if now < self.auto_deadline:
                self.set_auto_rotation(
                    self.escape_turn_direction,
                    self.auto_min_pwm,
                    "DEAD_END_TURN_LEFT" if self.escape_turn_direction > 0 else "DEAD_END_TURN_RIGHT",
                )
                return
            self.set_auto_motion(0, 0, "ESCAPE_COMPLETE")
            self.auto_state = "CRUISE"
            self.next_random_change = now
            return
        if self.auto_state == "BLOCKED":
            self.set_auto_motion(0, 0, "NO_SAFE_ESCAPE")
            if rear is not None and rear > self.brake_cm[3]:
                self.auto_state = "CRUISE"
            return
        if self.auto_state == "STOPPING":
            self.set_auto_motion(0, 0, "OBSTACLE_STOP")
            if not self.wheels_stopped() and now < self.auto_deadline:
                return
            self.start_scan(now)
            return
        if self.auto_state == "WAIT_LEFT" and now >= self.auto_deadline:
            self.scan_left = ultrasonic[0]
            right_inner = max(0, self.servo_center - 10)
            self.send_esp(f"SERVO_POS,{random.randint(min(self.servo_right, right_inner), max(self.servo_right, right_inner))}")
            self.auto_state, self.auto_deadline = "WAIT_RIGHT", now + 0.22
            return
        if self.auto_state == "WAIT_RIGHT" and now >= self.auto_deadline:
            self.scan_right = ultrasonic[0]
            self.send_esp(f"SERVO_POS,{self.servo_center}")
            self.auto_state, self.auto_deadline = "WAIT_CENTER", now + 0.12
            return
        if self.auto_state == "WAIT_CENTER":
            self.set_auto_motion(0, 0, "SCANNING_CENTER")
            if now < self.auto_deadline:
                return
            left_open = self.scan_left is not None and self.scan_left > self.brake_cm[0]
            right_open = self.scan_right is not None and self.scan_right > self.brake_cm[0]
            if left_open or right_open:
                choose_left = left_open and (not right_open or self.scan_left >= self.scan_right)
                self.set_auto_motion(270 if choose_left else 90, self.auto_min_pwm,
                                     "SCAN_LEFT" if choose_left else "SCAN_RIGHT")
                self.auto_state, self.auto_deadline = "AVOID", now + 0.55
            elif rear is not None and rear > self.stop_cm[3]:
                left_value = self.scan_left if self.scan_left is not None else -1.0
                right_value = self.scan_right if self.scan_right is not None else -1.0
                if abs(left_value - right_value) < 5.0:
                    self.escape_turn_direction = random.choice((-1.0, 1.0))
                else:
                    self.escape_turn_direction = 1.0 if left_value > right_value else -1.0
                self.set_auto_motion(180, self.auto_reverse_pwm, "DEAD_END_REVERSE")
                self.reverse_start_front = ultrasonic[0]
                self.auto_state = "REVERSE_ESCAPE"
                self.auto_deadline = now + self.auto_reverse_time_s
            else:
                self.set_auto_motion(0, 0, "NO_SAFE_ESCAPE")
                self.auto_state = "BLOCKED"
            return
        if self.auto_state == "AVOID":
            if self.auto_output_pwm > 0 and direction_is_blocked(self.auto_angle, distances, self.stop_cm):
                self.begin_stopping(now, "AVOID_BLOCKED")
                return
            if now < self.auto_deadline:
                return
            self.auto_state = "CRUISE"
        if front is None:
            self.set_auto_motion(0, 0, "FRONT_SENSOR_ERROR")
        elif front <= predictive_stop_distance_cm(self.stop_cm[0], self.body_vx):
            self.begin_stopping(now)
        elif left is not None and left <= self.stop_cm[1]:
            if not direction_is_blocked(30, distances, self.stop_cm):
                self.set_auto_motion(30, self.auto_min_pwm, "LEFT_CORNER_GUIDE")
            else:
                self.begin_stopping(now, "SIDES_BLOCKED")
        elif right is not None and right <= self.stop_cm[2]:
            if not direction_is_blocked(330, distances, self.stop_cm):
                self.set_auto_motion(330, self.auto_min_pwm, "RIGHT_CORNER_GUIDE")
            else:
                self.begin_stopping(now, "SIDES_BLOCKED")
        elif front < self.brake_cm[0]:
            self.set_auto_motion(0, self.brake_pwm(front, 0), "FRONT_BRAKE")
        elif left is not None and left < self.brake_cm[1]:
            self.set_auto_motion(15, self.brake_pwm(left, 1), "LEFT_LANE_GUIDE")
        elif right is not None and right < self.brake_cm[2]:
            self.set_auto_motion(345, self.brake_pwm(right, 2), "RIGHT_LANE_GUIDE")
        else:
            if now >= self.next_random_change:
                self.auto_angle = random.choice((0, 0, 0, 0, 30, 330, 45, 315))
                self.next_random_change = now + random.uniform(1.4, 3.0)
            if direction_is_blocked(self.auto_angle, distances, self.stop_cm):
                self.set_auto_motion(0, 0, "RANDOM_DIRECTION_BLOCKED")
                self.next_random_change = now
            else:
                self.set_auto_motion(self.auto_angle, self.auto_pwm, "RANDOM_SEARCH")

    def apply_heading_hold(self, vx: float, vy: float, wz: float) -> float:
        """Add IMU-yaw feedback to a pure-translation command.

        While the operator commands translation without rotation, the heading
        at the first sample becomes the hold target and every subsequent
        sample contributes a small corrective ``wz`` - this is what keeps a
        mecanum strafe or diagonal from curving when the wheels track at
        slightly different speeds.  Any commanded rotation, a stopped base or
        a stale IMU releases the hold so the operator (or Nav2) always owns
        the turn rate.

        The correction is deliberately **small and proportional to the
        translation speed** (same idea as PX4's MecanumRateControl).  On a
        diagonal the two "idle" wheels only differ from zero by the
        difference of vx and vy - a big correction would flip them backwards
        and turn a clean diagonal into a curve, so the yaw term is capped
        well below that difference.
        """
        now = time.monotonic()
        speed = math.hypot(vx, vy)
        translating = speed > 0.02
        rotating = abs(wz) > 0.05
        imu_fresh = (
            self.last_imu_yaw_time > 0.0
            and now - self.last_imu_yaw_time <= max(0.4, self.motion_guard_imu_timeout_s)
        )
        if not (self.heading_hold_enabled and translating and not rotating and imu_fresh):
            self.heading_hold.release()
            return wz
        if (
            not self.heading_hold.engaged
            or now - self._hold_last_update > 0.5
        ):
            # First sample of a translation, or a gap long enough that the
            # previous derivative/integral no longer describes this motion:
            # re-capture the heading instead of reacting to the jump.
            self.heading_hold.engage(self.imu_yaw_rad)
            self._hold_last_update = now
            return wz
        correction = self.heading_hold.update(
            self.imu_yaw_rad, now - self._hold_last_update
        )
        self._hold_last_update = now
        # Scale the correction with the commanded speed: the slower the
        # translation, the less yaw feedback it may add.
        max_speed = max(1e-6, float(self.vehicle.max_wheel_speed_mps))
        correction *= min(1.0, speed / max_speed)
        return wz + correction

    def on_cmd_vel(self, msg: Twist) -> None:
        """Accept only Nav2's final, smoothed command while in NAV mode."""
        if self.mode != "NAV":
            now = time.monotonic()
            if now - self.last_nav_mode_reject_log >= 2.0:
                self.get_logger().warning(
                    f"Nav2 command rejected: controller mode is {self.mode}, not NAV."
                )
                self.last_nav_mode_reject_log = now
            return
        self._apply_twist_command(msg, is_nav=True)

    def _accept_manual_source(self, msg: Twist, source: str) -> None:
        """Accept one MANUAL source at a time; ignore competing source writes."""
        if self.mode != "MANUAL":
            now = time.monotonic()
            if now - self.last_teleop_reject_log >= 2.0:
                self.get_logger().warning(
                    f"{source} command rejected: controller mode is "
                    f"{self.mode}, not MANUAL. Select ĐIỀU KHIỂN in the dashboard."
                )
                self.last_teleop_reject_log = now
            return
        now = time.monotonic()
        moving = any(abs(value) > 1e-4 for value in (
            msg.linear.x, msg.linear.y, msg.angular.z
        ))
        owner = self.manual_command_source
        owner_is_fresh = owner is not None and now < self.manual_command_source_until
        if owner_is_fresh and owner != source:
            if now - self.manual_source_conflict_log >= 2.0:
                self.get_logger().warning(
                    f"MANUAL command arbitration: {source} ignored while {owner} owns the base."
                )
                self.manual_source_conflict_log = now
            return
        if moving:
            self.manual_command_source = source
            # Match the controller's 0.6 s command-loss stop timeout. If a
            # source disappears, another operator source can take over after
            # the same safe-stop interval.
            self.manual_command_source_until = now + 0.6
        elif owner == source:
            self.manual_command_source = None
            self.manual_command_source_until = 0.0
        self._apply_twist_command(msg, is_nav=False)

    def on_gamepad_cmd_vel(self, msg: Twist) -> None:
        self._accept_manual_source(msg, "gamepad")

    def on_dashboard_cmd_vel(self, msg: Twist) -> None:
        self._accept_manual_source(msg, "dashboard")

    def on_nl_cmd_vel(self, msg: Twist) -> None:
        """AI assistant twist (ADR-030): only in mode NL, through the MANUAL safety path."""
        if self.mode != "NL":
            now = time.monotonic()
            if now - self.last_nl_reject_log >= 2.0:
                self.get_logger().warning(
                    f"AI (NL) command rejected: controller mode is {self.mode}, not NL."
                )
                self.last_nl_reject_log = now
            return
        self._apply_twist_command(msg, is_nav=False)

    def on_mit_cmd_vel(self, msg: Twist) -> None:
        """Accept MIT App Inventor commands only while MIT owns the base."""
        if self.mode != "MIT" or not self.mit_enabled:
            now = time.monotonic()
            if now - self.last_mit_reject_log >= 2.0:
                self.get_logger().warning(
                    f"MIT command rejected: controller mode is {self.mode}, not MIT."
                )
                self.last_mit_reject_log = now
            return
        values = (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            return
        # ADR-039: thanh kéo PWM tự do của dashboard (100–200) là trần tốc độ cho cả MIT app — điện thoại chỉ giảm thêm,
        # không vượt. Áp ở cổng an toàn cuối, kể cả với yêu cầu HTTP tự chế.
        speed_limit = pwm_speed_mps(self.manual_pwm_limit, self.vehicle.max_wheel_speed_mps)
        linear_speed = math.hypot(msg.linear.x, msg.linear.y)
        half_span = max(
            1e-6, (self.vehicle.wheelbase_m + self.vehicle.track_width_m) / 2.0
        )
        mit_pwm_cap = self.manual_pwm_limit
        scale = min(1.0, speed_limit / max(linear_speed, 1e-9))
        limited = Twist()
        limited.linear.x = msg.linear.x * scale
        limited.linear.y = msg.linear.y * scale
        angular_limit = speed_limit / half_span
        limited.angular.z = max(-angular_limit, min(angular_limit, msg.angular.z))
        self._apply_twist_command(
            limited, is_nav=False, output_pwm_limit=mit_pwm_cap
        )

    def on_mit_enabled(self, msg: Bool) -> None:
        """Require the dashboard's transient MIT permit in addition to MODE."""
        self.mit_enabled = bool(msg.data)

    def _apply_twist_command(
        self, msg: Twist, *, is_nav: bool,
        output_pwm_limit: Optional[int] = None,
    ) -> None:
        now = time.monotonic()
        command_values = (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z,
        )
        if not all(math.isfinite(value) for value in command_values):
            if is_nav:
                self.command_wheel_rpm(0.0, 0.0, 0.0, "MANUAL")
                self.send_esp("MOTION_HINT,0,0,0")
                self.last_command_time = now
                self.get_logger().error(
                    "Nav2 gửi Twist chứa NaN/Inf; đã dừng bánh để bảo vệ robot."
                )
            return
        if is_nav:
            encoder_age = (
                float("inf") if not self.last_esp_time
                else now - self.last_esp_time
            )
            if self.encoder_stale_active or encoder_age > self.encoder_fresh_timeout_s:
                # Do not let Nav2 continue open-loop when the wheel feedback
                # that anchors odometry has disappeared. Stop at the final
                # command boundary and make the missing signal explicit.
                self.command_wheel_rpm(0.0, 0.0, 0.0, "MANUAL")
                self.send_esp("MOTION_HINT,0,0,0")
                self.last_command_time = now
                if not self.nav_encoder_stale:
                    self.get_logger().warning(
                        "Nav2 safety stop: ESP32 encoder telemetry stale "
                        f"({encoder_age:.2f}s); wheel command forced to zero."
                    )
                self.nav_encoder_stale = True
                return
            if self.nav_encoder_stale:
                self.get_logger().info(
                    "ESP32 encoder telemetry recovered; Nav2 commands may pass again."
                )
                self.nav_encoder_stale = False
            scan_age = (
                float("inf") if not self.last_nav_scan_time
                else now - self.last_nav_scan_time
            )
            if scan_age > self.nav_scan_timeout_s:
                # The obstacle layer can otherwise hold a previously received
                # costmap while the tunnel stops delivering new LaserScans.
                # Zero at the final command boundary; the STM32 watchdog is a
                # second independent stop if the gateway command path vanishes.
                self.command_wheel_rpm(0.0, 0.0, 0.0, "MANUAL")
                self.send_esp("MOTION_HINT,0,0,0")
                self.last_command_time = now
                if not self.nav_scan_stale:
                    self.get_logger().warning(
                        f"Nav2 safety stop: /scan/local stale ({scan_age:.2f}s); "
                        "wheel command forced to zero."
                    )
                self.nav_scan_stale = True
                return
            if self.nav_scan_stale:
                self.get_logger().info(
                    "/scan/local recovered; Nav2 commands may pass again."
                )
                self.nav_scan_stale = False
            # Arm the STM32's Nav2 PWM policy with a zero-speed WHEELRPM
            # command before allowing any nonzero target through. MODE,
            # MANUAL (including a dashboard reassert after controller respawn)
            # deliberately clears the firmware cap, so the first low-RPM
            # Nav2 command must never reach an unarmed/older firmware build.
            stm_age = now - self.last_stm_time if self.last_stm_time else float("inf")
            telemetry = self.stm_telemetry
            effective_nav_pwm_limit = None
            nav_closed_loop = self.nav_closed_loop_ready(now)
            try:
                reported_cap = int(telemetry.get("nav_pwm_limit", 0))
                reported_pwm_hz = int(telemetry.get("pwm_hz", 0))
                nav_pwm_ready = (
                    # STM32 is configured for 2 Hz telemetry (500 ms period);
                    # tolerate one period plus transport jitter.
                    stm_age <= 0.8
                    and telemetry.get("fw") == "GATEWAY_V3_NAVPWM120_20K_ARMED"
                    and int(telemetry.get("nav_pwm_active", 0)) == 1
                    # A firmware-confirmed lower cap remains safe. Use that
                    # effective cap for DWB and wheel commands instead of
                    # deadlocking Nav2 when firmware clamps the request (e.g.
                    # request 255, confirmed 200). The log reports both values.
                    and 120 <= reported_cap <= self.nav_pwm_limit
                    and reported_pwm_hz >= 20000
                    and int(telemetry.get("link_ok", 0)) == 1
                    and int(telemetry.get("safety_stop", 1)) == 0
                )
                if nav_pwm_ready:
                    effective_nav_pwm_limit = reported_cap
                if nav_closed_loop:
                    # ADR-049: PID + encoder tươi ⇒ WHEELRPM KHÔNG kèm trần: firmware đã nạp kẹp trần NAV ở 200 (≈ 45 rpm, đo 2026-11-20)
                    # ⇒ Nav2 đòi 60 rpm chỉ được 45, PID bão hoà ⇒ chậm + giật. Không trần: 60 rpm đạt, ±2.6 rpm. Tốc độ vẫn bị chặn bởi
                    # RPM đích (firmware kẹp maxMotorRPM) + SpeedLimit thanh Nav2 + collision monitor + watchdog/ESP32 dừng khẩn.
                    nav_pwm_ready = (
                        stm_age <= 0.8
                        and telemetry.get("fw") == "GATEWAY_V3_NAVPWM120_20K_ARMED"
                        and int(telemetry.get("link_ok", 0)) == 1
                        and int(telemetry.get("safety_stop", 1)) == 0
                    )
            except (TypeError, ValueError, OverflowError):
                nav_pwm_ready = False
            if not nav_pwm_ready:
                # Zero RPM with the selected cap turns on and confirms the
                # STM32 floor policy. Keep retrying at the normal Nav2 command
                # cadence; motion starts only after fresh matching telemetry.
                self.command_wheel_rpm(
                    0.0, 0.0, 0.0, "MANUAL",
                    output_pwm_limit=None if nav_closed_loop else self.nav_pwm_limit,
                )
                self.send_esp("MOTION_HINT,0,0,0")
                self.last_command_time = now
                if now - self.last_nav_command_log >= 2.0:
                    self.get_logger().warning(
                        "Nav2 giữ bánh ở 0 RPM để xác nhận PWM an toàn từ STM32 "
                        f"(fw={telemetry.get('fw', 'unknown')}, "
                        f"active={telemetry.get('nav_pwm_active')}, "
                        f"requested_cap={self.nav_pwm_limit}, "
                        f"confirmed_cap={telemetry.get('nav_pwm_limit')}, "
                        f"PWM-Hz={telemetry.get('pwm_hz')}, "
                        f"telemetry_age={stm_age:.2f}s)."
                    )
                    self.last_nav_command_log = now
                return
            # Recalculate DWB's speed envelope from the cap that the STM32
            # actually reports, so it cannot plan commands above this ceiling.
            self.publish_nav2_speed_limit()
        # The PWM ceiling is applied again on the STM32 after PID and trim.
        # Scaling the target here keeps the speed controller from demanding
        # an unreachable wheel RPM under that hard output ceiling.
        # DWB already applies the PWM-derived speed limit internally. This is
        # the independent dashboard speed slider; Shim rotation is scaled via
        # its runtime parameter to avoid multiplying the PWM ratio twice.
        scale = self.nav_speed_scale if is_nav else 1.0
        nav_pwm_floor_applied = False
        vx, vy, requested_wz = (
            msg.linear.x * scale,
            msg.linear.y * scale,
            msg.angular.z * scale,
        )
        if is_nav:
            # Clamp lateral first, then scale the XY vector together so a
            # diagonal keeps its direction instead of changing into a curve.
            vy = max(-self.nav_max_lateral_speed_mps,
                     min(self.nav_max_lateral_speed_mps, vy))
            xy_speed = math.hypot(vx, vy)
            if xy_speed > self.nav_max_xy_speed_mps:
                factor = self.nav_max_xy_speed_mps / xy_speed
                vx *= factor
                vy *= factor
            requested_wz = max(-self.nav_max_rotation_radps,
                               min(self.nav_max_rotation_radps, requested_wz))
            # Keep ordinary Nav2 commands above the motor's measured
            # breakaway region. Do this only when Collision Monitor passed
            # the command through unchanged; never raise a safety-limited
            # slowdown back up. Scaling the full twist preserves mecanum
            # direction and the wheel RPM ratios for diagonals/arcs.
            raw_age = now - self.latest_nav_raw_cmd_time
            raw = self.latest_nav_raw_cmd
            safe_mag = math.sqrt(msg.linear.x**2 + msg.linear.y**2 + msg.angular.z**2)
            raw_is_fresh = (
                isinstance(raw, (tuple, list))
                and len(raw) == 3
                and raw_age <= 0.30
                and all(math.isfinite(float(value)) for value in raw)
            )
            # `/cmd_vel` can arrive before its diagnostic pre-monitor copy,
            # and after controller respawn that cache is intentionally empty.
            # Treat missing/stale raw data as unknown; never index None and
            # never raise a low-speed command based on an absent safety sample.
            raw_mag = (
                math.sqrt(raw[0]**2 + raw[1]**2 + raw[2]**2)
                if raw_is_fresh else 0.0
            )
            collision_limited = (
                raw_is_fresh
                and raw_mag > 1e-4
                and abs(safe_mag - raw_mag) > max(0.015, 0.05 * raw_mag)
            )
            if not collision_limited and raw_is_fresh:
                # Pure noise is still zeroed so it is not amplified to the motor
                # breakaway speed. ADR-146: the old 0.02 m/s / 0.12 rad/s zone
                # also ate MPPI's final approach (0.016 m/s) and the robot
                # stalled 8-16 cm from every goal.
                if nav_command_is_noise(
                    xy_speed, requested_wz,
                    self.nav_tiny_cmd_xy_mps, self.nav_tiny_cmd_wz_radps,
                ):
                    vx = 0.0
                    vy = 0.0
                    requested_wz = 0.0
                wheel_rpm_preview = body_to_wheel_rpm(
                    vx, vy, requested_wz,
                    self.vehicle.wheelbase_m,
                    self.vehicle.track_width_m,
                    self.vehicle.wheel_radius_m,
                    self.vehicle.max_motor_rpm,
                )
                peak_rpm = max((abs(value) for value in wheel_rpm_preview), default=0.0)
                # Was a fixed 120/255 * max_motor_rpm (28.2 RPM, ~0.12 m/s) for
                # the old P-only wheel loop; with the integral PID (ADR-015)
                # the measured smooth minimum is ~16 RPM (ADR-016), so slow
                # Nav2 approach speeds are no longer doubled.
                factor = nav_low_speed_boost_factor(
                    peak_rpm, self.nav_min_wheel_rpm, math.hypot(vx, vy), requested_wz,
                    self.nav_max_xy_speed_mps, self.nav_max_rotation_radps,
                )
                if factor > 1.0:
                    vx *= factor
                    vy *= factor
                    requested_wz *= factor
                    nav_pwm_floor_applied = True
        if is_nav:
            # Nav2's DWB controller already closes the loop on the planned
            # path and goal heading. Adding the manual IMU heading-hold here
            # creates a second yaw controller with a different target; that
            # can bend a straight Nav2 path or keep rotating against DWB.
            self.heading_hold.release()
            wz = requested_wz
        else:
            wz = self.apply_heading_hold(vx, vy, requested_wz)
        closed_loop_fresh = (
            self.pid_enabled
            and self.last_esp_time > 0.0
            and now - self.last_esp_time <= 0.25
        )
        pwm_limit = (
            (None if nav_closed_loop else effective_nav_pwm_limit) if is_nav else output_pwm_limit
        )
        pwm_floor = None
        # ADR-084 (opt-in): giảm dần lệnh tay từ 0.15 s tới ngưỡng dừng ADR-050
        # 0.30 s. Không nới ngưỡng dừng, không chạy mù thêm; chỉ tránh nhảy
        # 100 % → 0 đột ngột khi encoder về theo cụm qua tunnel.
        if (
            not is_nav
            and self.mode in ("MANUAL", "NL")
            and getattr(self, "slam_teleop_smoothing", False)
            and self.pid_enabled
            and self.last_esp_time > 0.0
        ):
            smooth_age = now - self.last_esp_time
            smooth_factor = slam_teleop_smooth_factor(
                smooth_age, SLAM_TELEOP_SMOOTH_START_S, ENCODER_STALL_HOLD_S
            )
            if 0.0 < smooth_factor < 1.0:
                vx *= smooth_factor
                vy *= smooth_factor
                wz *= smooth_factor
                if now - getattr(self, "_last_smooth_log", 0.0) >= 1.0:
                    self._last_smooth_log = now
                    self.get_logger().warning(
                        f"ADR-084: encoder trễ {smooth_age:.2f}s — giảm lệnh tay xuống "
                        f"{smooth_factor:.0%} trước ngưỡng dừng {ENCODER_STALL_HOLD_S:.2f}s."
                    )
        if (not is_nav and self.mode in ("MANUAL", "NL") and self.pid_enabled and self.last_esp_time > 0.0
                and now - self.last_esp_time > ENCODER_STALL_HOLD_S and any(abs(v) > 1e-6 for v in (vx, vy, wz))):
            # ADR-050: Wi-Fi nghẽn (đo: encoder hở tới 0.32 s, scan 0.39 s) ⇒ không chạy mù: odometry/SLAM mất dữ liệu đúng lúc xe
            # đang chạy ⇒ map nhòe/chồng. Giữ 0 tới khi encoder về lại (lệnh tiếp theo chạy tiếp).
            if now - getattr(self, "_last_stall_log", 0.0) >= 2.0:
                self._last_stall_log = now
                self.get_logger().warning(
                    f"Encoder ESP32 trễ {now - self.last_esp_time:.2f}s (Wi-Fi nghẽn) — tạm giữ lệnh lái tay = 0.")
            vx = vy = wz = 0.0
        if not is_nav and pwm_limit is None and self.mode in ("MANUAL", "NL"):
            pwm_limit = self.manual_pwm_limit
            if closed_loop_fresh:
                # ADR-046: thanh PWM là giới hạn TỐC ĐỘ bánh (100 ≈ 30 rpm … 200 ≈ 60 rpm); PID được dùng duty tới trần 200 với sàn
                # khởi động 140. Trước đây thanh 100 ghim duty ±120 < ngưỡng khởi động ⇒ quay tại chỗ chỉ vài bánh chạy.
                vx, vy, wz = manual_speed_capped_twist(
                    vx, vy, wz, self.manual_pwm_limit, self.vehicle.wheelbase_m, self.vehicle.track_width_m,
                    self.vehicle.wheel_radius_m, self.vehicle.max_motor_rpm)
                # ADR-049: vòng kín ⇒ KHÔNG gửi trần: firmware đã nạp kẹp mọi trần ở 200 ⇒ 60 rpm chỉ được 42–45 rpm, bánh RL (ma sát lớn)
                # chậm hơn 7 % ⇒ PID bão hoà không cân được ⇒ xe lệch khi đi ngang/chéo. Tốc độ vẫn giới hạn bằng RPM đích ở trên.
                pwm_limit, pwm_floor = None, None
        wheel_rpm = self.command_wheel_rpm(
            vx, vy, wz, "MANUAL", output_pwm_limit=pwm_limit, pwm_floor=pwm_floor
        )
        mit_rotation = (
            self.mode == "MIT"
            and math.hypot(vx, vy) <= 1e-6
            and abs(wz) > 1e-6
        )
        log_interval = 0.5 if mit_rotation else 2.0
        if not is_nav and now - self.last_teleop_command_log >= log_interval:
            actual_pwm = self.stm_telemetry.get("pwm")
            pwm_summary = "; STM32 telemetry stale/unavailable"
            if (isinstance(actual_pwm, list) and len(actual_pwm) >= 4
                    and now - self.last_stm_time <= 0.8):
                try:
                    stm_target = self.stm_telemetry.get("target_rpm")
                    target_summary = (
                        "; STM32 target RPM FL/FR/RL/RR="
                        + "/".join(f"{float(value):.1f}" for value in stm_target[:4])
                        if isinstance(stm_target, list) and len(stm_target) >= 4
                        else ""
                    )
                    trim = self.stm_telemetry.get("trim")
                    trim_summary = (
                        "; trim=" + "/".join(str(int(value)) for value in trim[:4])
                        if isinstance(trim, list) and len(trim) >= 4
                        else ""
                    )
                    measured = self.stm_telemetry.get("rpm")
                    measured_summary = (
                        "; STM32 measured RPM FL/FR/RL/RR="
                        + "/".join(f"{float(value):.1f}" for value in measured[:4])
                        if isinstance(measured, list) and len(measured) >= 4
                        else ""
                    )
                    pwm_summary = (
                        "; STM32 PWM FL/FR/RL/RR="
                        + "/".join(
                            str(int(round(float(value)))) for value in actual_pwm[:4]
                        )
                        + target_summary + measured_summary + trim_summary
                        + f"; STM32 fw={self.stm_telemetry.get('fw')}"
                        + f"; STM32 PID={self.stm_telemetry.get('pid_enabled')}"
                        + f"; safety_stop={self.stm_telemetry.get('safety_stop')}"
                        + f"; link_ok={self.stm_telemetry.get('link_ok')}"
                        + f"; PWM cap={self.manual_pwm_limit if self.mode == 'MANUAL' else output_pwm_limit}"
                        + f"; active PWM floor={self.stm_telemetry.get('active_pwm_floor')}"
                        + f"; cap_active={self.stm_telemetry.get('nav_pwm_active')}"
                    )
                except (TypeError, ValueError, OverflowError):
                    pass
            self.get_logger().info(
                f"{self.mode} command accepted: "
                f"vx={vx:.3f}, vy={vy:.3f}, wz={wz:.3f}; "
                "wheel RPM FL/FR/RL/RR="
                + "/".join(f"{value:.1f}" for value in wheel_rpm)
                + f"; PID={'on' if closed_loop_fresh else 'open-loop'}"
                + (f"; output PWM ceiling={output_pwm_limit}"
                   if self.mode == "MIT" and output_pwm_limit is not None else "")
                + pwm_summary
            )
            self.last_teleop_command_log = now
        if is_nav and now - self.last_nav_command_log >= 2.0:
            raw_cmd = (
                self.latest_nav_raw_cmd
                if now - self.latest_nav_raw_cmd_time <= 0.30
                else None
            )
            raw_summary = (
                "; pre-CollisionMonitor vx/vy/wz="
                + "/".join(f"{value:.3f}" for value in raw_cmd)
                if raw_cmd is not None else "; pre-CollisionMonitor command stale"
            )
            actual_pwm = self.stm_telemetry.get("pwm")
            reported_target_rpm = self.stm_telemetry.get("target_rpm")
            fw_version = str(self.stm_telemetry.get("fw", "unknown"))
            nav_pwm_active = self.stm_telemetry.get("nav_pwm_active")
            reported_nav_limit = self.stm_telemetry.get("nav_pwm_limit")
            pwm_frequency = self.stm_telemetry.get("pwm_hz", "unknown")
            moving_wheels = [
                i for i, value in enumerate(wheel_rpm) if abs(value) >= 1.0
            ]
            pwm_summary = (
                "; PWM thực FL/FR/RL/RR="
                + "/".join(str(int(round(float(value)))) for value in actual_pwm[:4])
                + f"; Nav2 PWM cap={self.nav_pwm_limit}; STM32 fw={fw_version}"
                + f"; cap-active={nav_pwm_active}; fw-cap={reported_nav_limit}; PWM-Hz={pwm_frequency}"
                if (time.monotonic() - self.last_stm_time <= 0.8
                    and isinstance(actual_pwm, list) and len(actual_pwm) >= 4)
                else f"; STM32 PWM telemetry stale/unavailable; Nav2 PWM cap={self.nav_pwm_limit}"
            )
            if (
                isinstance(actual_pwm, list) and len(actual_pwm) >= 4
                and time.monotonic() - self.last_stm_time <= 0.8
                and moving_wheels
                and (
                    fw_version != "GATEWAY_V3_NAVPWM120_20K_ARMED"
                    or nav_pwm_active != 1
                    or (
                        isinstance(reported_target_rpm, list)
                        and len(reported_target_rpm) >= 4
                        and any(
                            abs(wheel_rpm[i]) >= (120.0 / 255.0) * self.vehicle.max_motor_rpm
                            and abs(float(reported_target_rpm[i]) - wheel_rpm[i])
                            <= max(5.0, 0.2 * abs(wheel_rpm[i]))
                            and abs(float(actual_pwm[i])) < 120
                            for i in moving_wheels
                        )
                    )
                )
            ):
                self.get_logger().error(
                    "STM32 PWM đang thấp hơn sàn 120 cho wheel target hiện tại; "
                    f"(fw={fw_version}, active={nav_pwm_active}, cap={reported_nav_limit}, "
                    f"PWM={actual_pwm[:4]}). Kiểm tra phản hồi PWM/firmware STM32."
                )
            self.get_logger().info(
                "Nav2 command accepted: "
                f"vx={vx:.3f}, vy={vy:.3f}, wz={wz:.3f}; "
                "wheel RPM FL/FR/RL/RR="
                + "/".join(f"{value:.1f}" for value in wheel_rpm)
                + f"; PID={'on' if closed_loop_fresh else 'open-loop'}"
                + ("; PWM-floor velocity applied" if nav_pwm_floor_applied else "")
                + pwm_summary
                + raw_summary
            )
            self.last_nav_command_log = now
        speed = math.hypot(vx, vy)
        if speed > 1e-4:
            angle = (-math.degrees(math.atan2(vy, vx))) % 360.0
            pwm = clamp_pwm(min(1.0, speed / self.vehicle.max_wheel_speed_mps) * MANUAL_PWM_MAX)
        else:
            angle = 0.0
            pwm = clamp_pwm(min(1.0, abs(requested_wz) / 2.0) * MANUAL_PWM_MAX)
        self.send_esp(f"MOTION_HINT,{angle:g},{pwm},{wz:g}")
        self.last_command_time = time.monotonic()

    def on_nav_speed_scale(self, msg: Float32) -> None:
        """Accept a bounded speed factor for Nav2 motion commands."""
        try:
            value = float(msg.data)
        except (TypeError, ValueError):
            return
        if math.isfinite(value):
            self.nav_speed_scale = max(0.30, min(1.0, value))
            self.publish_nav2_speed_limit()

    def on_nav_pwm_limit(self, msg: Int32) -> None:
        """Bound Nav2's final motor duty cycle; manual driving is unaffected."""
        try:
            value = int(msg.data)
        except (TypeError, ValueError):
            return
        self.nav_pwm_limit = max(PWM_MIN, min(MANUAL_PWM_MAX, value))
        self.publish_nav2_speed_limit()

    def nav_closed_loop_ready(self, now: float) -> bool:
        """ADR-049: PID bánh bật + encoder ESP32 tươi (≤ 0.25 s) ⇒ Nav2 lái bằng RPM vòng kín, không trần duty."""
        return bool(self.pid_enabled and self.last_esp_time > 0.0 and now - self.last_esp_time <= 0.25)

    def confirmed_nav_pwm_limit(self) -> Optional[int]:
        """Return the fresh, safe STM32 cap usable by Nav2, if it is armed."""
        now = time.monotonic()
        if not self.last_stm_time or now - self.last_stm_time > 0.8:
            return None
        telemetry = self.stm_telemetry
        try:
            reported = int(telemetry.get("nav_pwm_limit", 0))
            ready = (
                telemetry.get("fw") == "GATEWAY_V3_NAVPWM120_20K_ARMED"
                and int(telemetry.get("nav_pwm_active", 0)) == 1
                and 120 <= reported <= self.nav_pwm_limit
                and int(telemetry.get("pwm_hz", 0)) >= 20000
                and int(telemetry.get("link_ok", 0)) == 1
                and int(telemetry.get("safety_stop", 1)) == 0
            )
        except (TypeError, ValueError, OverflowError):
            return None
        return reported if ready else None

    def on_manual_pwm_limit(self, msg: Int32) -> None:
        """Set the common MANUAL PWM cap for gamepad and dashboard commands."""
        try:
            value = int(msg.data)
        except (TypeError, ValueError):
            return
        self.manual_pwm_limit = max(MANUAL_PWM_MIN, min(MANUAL_PWM_MAX, value))

    def on_slam_teleop_smoothing(self, msg: Bool) -> None:
        """ADR-084: dashboard bật/tắt làm mượt tay cầm mà không cần restart controller."""
        enabled = bool(msg.data)
        if enabled == self.slam_teleop_smoothing:
            return
        self.slam_teleop_smoothing = enabled
        self.get_logger().info(
            f"ADR-084: làm mượt tay cầm khi SLAM {'BẬT' if enabled else 'TẮT'}"
        )

    def on_nav_raw_cmd(self, msg: Twist) -> None:
        """Remember the pre-safety-filter velocity for diagnosis only."""
        self.latest_nav_raw_cmd = (
            float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
        )
        self.latest_nav_raw_cmd_time = time.monotonic()

    def note_link_event(self, now: float) -> None:
        """ADR-153: ghi một sự kiện link xấu (scan trễ bị bỏ / encoder stale)."""
        events = getattr(self, "link_events", None)
        if events is None:
            events = self.link_events = []
        events.append(now)
        cutoff = now - LINK_EVENT_WINDOW_S
        while events and events[0] < cutoff:
            events.pop(0)

    def current_link_speed_factor(self) -> float:
        factor = link_speed_factor(getattr(self, "link_events", []), time.monotonic())
        previous = getattr(self, "link_factor_logged", 1.0)
        if factor != previous:
            self.link_factor_logged = factor
            if factor < 1.0:
                self.get_logger().warning(
                    f"Đường truyền Pi xấu (scan trễ/encoder stale) — giới hạn tốc độ Nav2 còn {factor * 100:.0f} % [ADR-153].")
            else:
                self.get_logger().info("Đường truyền Pi ổn định lại — trả tốc độ Nav2 100 % [ADR-153].")
        return factor

    def publish_nav2_speed_limit(self) -> None:
        """Scale Nav2's velocity envelope against the firmware's calibrated cap.

        The installed GATEWAY_V3_NAVPWM120_20K_ARMED firmware reports 200 as
        its maximum usable cap. Treating that as 200/255 reduced the Nav2
        speed envelope to 78% even when the operator had selected the actual
        firmware maximum. The final PWM cap remains enforced independently by
        STM32; this ratio only scales the planner when the operator selects a
        lower cap.
        """
        confirmed_cap = self.confirmed_nav_pwm_limit()
        firmware_full_scale = 200.0
        # ADR-049: thanh "PWM tối đa Nav2" (100–200) = giới hạn TỐC ĐỘ (200 ⇒ 100 %); trần duty thật do PID/vòng kín (tới 255).
        effective_cap = min(float(self.nav_pwm_limit), float(confirmed_cap or self.nav_pwm_limit), firmware_full_scale)
        ratio = min(1.0, max(0.0, effective_cap / firmware_full_scale))
        if self.nav2_speed_limit_pub.get_subscription_count() == 0:
            return
        message = SpeedLimit()
        message.percentage = True
        last = getattr(self, "last_person_near", None)
        age = None if last is None else time.monotonic() - last
        link_factor = self.current_link_speed_factor()
        message.speed_limit = nav_speed_percent(100.0 * ratio * link_factor, age,
                                                getattr(self, "nav_person_slowdown", False),
                                                getattr(self, "nav_person_speed_pct", 40.0))
        self.nav2_speed_limit_pub.publish(message)

    def on_scene_person(self, msg: String) -> None:
        """ADR-041: /scene của scene_perception — chỉ đọc cờ person_near (YOLO + LiDAR/depth)."""
        try:
            near = bool(json.loads(msg.data).get("person_near"))
        except (json.JSONDecodeError, AttributeError, TypeError):
            return
        if near:
            self.last_person_near = time.monotonic()
        self.refresh_person_slowdown()

    def refresh_person_slowdown(self) -> None:
        age = None if self.last_person_near is None else time.monotonic() - self.last_person_near
        slowed = nav_speed_percent(100.0, age, self.nav_person_slowdown, self.nav_person_speed_pct) < 100.0
        if slowed != self.nav_person_slowed:
            self.nav_person_slowed = slowed
            self.get_logger().info("Camera thấy người gần — Nav2 giảm còn "
                                   f"{self.nav_person_speed_pct:.0f} %" if slowed else "Hết người gần — Nav2 trở lại tốc độ thường")
            self.publish_nav2_speed_limit()

    def nav_speed_caps(self) -> tuple:
        """ADR-044: trần vận tốc Nav2 (tiến, ngang, quay, tỉ lệ) theo thông số xe — xe mặc định ⇒ 0.25 / 0.18 / 1.10 như cũ."""
        from .config import VehicleConfig
        base = VehicleConfig()
        scale = self.vehicle.max_wheel_speed_mps / base.max_wheel_speed_mps
        span = (self.vehicle.wheelbase_m + self.vehicle.track_width_m) / (base.wheelbase_m + base.track_width_m)
        return 0.25 * scale, 0.18 * scale, 1.10 * scale / span, scale

    def on_nav_speed_limits(self, msg: Float32MultiArray) -> None:
        """Apply operator-configured Nav2 velocity caps from the dashboard."""
        try:
            diagonal, lateral, rotation = (float(value) for value in msg.data)
        except (TypeError, ValueError):
            return
        if not all(math.isfinite(value) and value > 0.0
                   for value in (diagonal, lateral, rotation)):
            return
        caps = self.nav_speed_caps()                      # ADR-044: trần theo thông số xe
        self.nav_max_xy_speed_mps = min(caps[0], diagonal)
        self.nav_max_lateral_speed_mps = min(caps[1], lateral)
        self.nav_max_rotation_radps = min(caps[2], rotation)
        self.publish_nav2_speed_limit()

    def on_command(self, msg: String) -> None:
        try:
            request = json.loads(msg.data)
            target, command = str(request.get("target", "both")), str(request["command"]).strip()
        except (json.JSONDecodeError, KeyError, TypeError):
            return
        if "\n" in command or "\r" in command:
            return
        parts, head = command.split(","), command.split(",", 1)[0].upper()
        if head == "MODE":
            requested = parts[1].upper() if len(parts) > 1 else "STOP"
            self.mode = normalize_control_mode(requested)
            self.manual_command_source = None
            self.manual_command_source_until = 0.0
            self.auto_state, self.auto_reason = "CRUISE", self.mode
            self.last_auto_command = None
            self.heading_hold.release()
            self.motion_validator.reset()
            self.manual_loop_override = False
            if mcu_mode_for(self.mode) != self.mode:
                # NAV, MIT and NL are laptop-side owners using the MCU's MANUAL
                # wheel protocol; firmware must not arbitrate input sources.
                command = f"MODE,{mcu_mode_for(self.mode)}"
        elif head == "STOP":
            self.mode, self.auto_output_pwm, self.auto_reason = "STOP", 0, "STOP"
            self.manual_command_source = None
            self.manual_command_source_until = 0.0
            self.target_rpm = [0.0, 0.0, 0.0, 0.0]
            self.last_auto_command = None
            self.heading_hold.release()
            self.manual_loop_override = False
        elif head in ("PWM4", "WHEELRPM"):
            if self.mode != "MANUAL":
                self.get_logger().warning(
                    f"{head} command rejected: wheel calibration is allowed only in MANUAL mode."
                )
                return
            # Manual hardware/speed calibration from the "Hiệu chuẩn bánh" tab:
            # take over the loop so heartbeat/auto-closed-loop stay quiet until
            # STOP.  PIDEN is deliberately not listed here — it stays in the
            # normal passthrough below so the dashboard's safety-gated PID
            # checkbox keeps syncing self.pid_enabled.
            if head == "PWM4" or (head == "WHEELRPM" and self.mode == "MANUAL"):
                self.manual_loop_override = True
        elif head == "AUTO_PWM" and len(parts) > 1:
            self.auto_pwm = clamp_pwm(max(PWM_MIN, int(float(parts[1]))))
        elif head == "AUTO_MIN" and len(parts) > 1:
            self.auto_min_pwm = clamp_pwm(max(PWM_MIN, int(float(parts[1]))))
        elif head == "AUTO_REVERSE_PWM" and len(parts) > 1:
            self.auto_reverse_pwm = clamp_pwm(max(PWM_MIN, int(float(parts[1]))))
        elif head == "AUTO_REVERSE_TIME" and len(parts) > 1:
            self.auto_reverse_time_s = max(0.2, min(5.0, float(parts[1])))
        elif head == "PIDEN" and len(parts) > 1:
            if self.mode not in ("STOP", "MANUAL"):
                self.get_logger().warning(
                    f"PIDEN command rejected while controller mode is {self.mode}."
                )
                return
            self.pid_enabled = int(float(parts[1])) != 0
        elif head == "MOTIONGUARD" and len(parts) > 1:
            self.motion_validator.enabled = int(float(parts[1])) != 0
            self.motion_validator.reset()
            self.get_logger().info(
                "Chặn odometry khi bánh quay tại chỗ: "
                + ("BẬT" if self.motion_validator.enabled else "TẮT")
            )
            return
        elif head == "SENSOR" and len(parts) >= 4:
            names = {name.upper(): i for i, name in enumerate(self.SENSOR_NAMES)}
            if parts[1].upper() in names:
                i = names[parts[1].upper()]
                brake, stop = float(parts[2]), float(parts[3])
                if brake > stop >= 2:
                    self.brake_cm[i], self.stop_cm[i] = brake, stop
        elif head == "SERVO" and len(parts) >= 4:
            left, center, right = map(int, parts[1:4])
            if 0 <= right < center < left <= 180:
                self.servo_left, self.servo_center, self.servo_right = left, center, right
        elif head == "VEH" and len(parts) >= 7:
            values = list(map(float, parts[1:7]))
            self.vehicle.wheel_diameter_m, self.vehicle.wheelbase_m, self.vehicle.track_width_m = values[0] / 1000.0, values[1] / 1000.0, values[2] / 1000.0
            self.vehicle.encoder_ppr_motor, self.vehicle.gear_ratio, self.vehicle.max_motor_rpm = values[3:6]
            self.vehicle.validate()
        elif head == "CPR4" and len(parts) == 5:
            try:
                values = validate_encoder_cpr(parts[1:5])
                save_encoder_cpr(values, self.encoder_calibration_file)
                self.vehicle.encoder_counts_per_wheel_rev = values
                self.vehicle.validate()
                self.get_logger().info(
                    "Đã lưu CPR FL/FR/RL/RR=" + "/".join(f"{value:g}" for value in values)
                )
            except (ValueError, OSError) as exc:
                self.get_logger().warning(f"Không lưu được CPR: {exc}")
                return
        elif head == "CPR_RESET":
            try:
                delete_encoder_cpr(self.encoder_calibration_file)
                self.vehicle.encoder_counts_per_wheel_rev = self.default_encoder_cpr
                self.vehicle.validate()
                self.get_logger().info("Đã xóa CPR tùy chỉnh; dùng lại CPR mặc định của cấu hình ROS")
            except OSError as exc:
                self.get_logger().warning(f"Không xóa được CPR đã lưu: {exc}")
                return
        elif head == "MOTORPOL4" and len(parts) == 5:
            try:
                self.motor_polarity = save_motor_polarity(
                    validate_motor_polarity(parts[1:5]), self.motor_polarity_file
                )
                self.send_stm("MOTORPOL4," + ",".join(map(str, self.motor_polarity)))
                self.get_logger().info(
                    "Đã lưu cực tính motor FL/FR/RL/RR="
                    + "/".join(map(str, self.motor_polarity))
                )
            except (ValueError, OSError) as exc:
                self.get_logger().warning(f"Không lưu được cực tính motor: {exc}")
                return
        elif head == "PIDW" and len(parts) == 5:
            # Per-wheel speed-PID gain from the dashboard.  The STM32 keeps
            # it only in RAM, so it is also stored locally and pushed again
            # with the heartbeat.
            wheel = parts[1].upper()
            if wheel not in self.wheel_pid:
                self.get_logger().warning(f"Bánh không hợp lệ cho PIDW: {parts[1]}")
                return
            try:
                gains = validate_wheel_pid(
                    {**self.wheel_pid, wheel: (parts[2], parts[3], parts[4])}
                )
            except ValueError as exc:
                self.get_logger().warning(f"PID không hợp lệ: {exc}")
                return
            self.wheel_pid = gains
            self.send_stm("PIDW,{},{:.5f},{:.5f},{:.5f}".format(wheel, *gains[wheel]))
            try:
                save_wheel_pid(self.wheel_pid, self.wheel_trim, self.wheel_pid_file)
            except OSError as exc:
                self.get_logger().warning(f"Không lưu được PID bánh: {exc}")
                return
            self.get_logger().info(
                f"Đã lưu PID {wheel} kp={gains[wheel][0]:g} ki={gains[wheel][1]:g} kd={gains[wheel][2]:g}"
            )
        elif head == "TRIM" and len(parts) == 5:
            # Operator-supplied trim (dashboard "Áp dụng PID") becomes the
            # learner's baseline so the auto-calibration and the button never
            # fight over the STM32's pwmTrim registers.
            try:
                values = validate_wheel_trim(parts[1:5])
            except ValueError as exc:
                self.get_logger().warning(f"Trim PWM không hợp lệ: {exc}")
                return
            self.trim_learner.set_trims(values)
            self.sync_trim(persist=True)
            return
        elif head == "TRIM_RESET":
            self.trim_learner.reset()
            self.sync_trim(persist=True)
            self.get_logger().info("Đã xóa toàn bộ PWM trim; quay lại trim = 0.")
            return
        elif head == "DRIVE" and len(parts) >= 3:
            if self.mode != "MANUAL":
                return
            self.manual_angle, self.manual_pwm = float(parts[1]), int(float(parts[2]))
            pwm = clamp_pwm(self.manual_pwm)
            vx, vy = angle_pwm_to_twist(
                self.manual_angle, pwm, self.vehicle.max_wheel_speed_mps
            )
            wz = self.apply_heading_hold(vx, vy, 0.0)
            self.command_wheel_rpm(vx, vy, wz, "MANUAL")
            self.send_esp(f"MOTION_HINT,{self.manual_angle:g},{pwm},0")
            self.last_command_time = time.monotonic()
            return
        elif head == "MANUAL" and len(parts) >= 3:
            if self.mode != "MANUAL":
                self.get_logger().warning(
                    f"MANUAL command rejected while controller mode is {self.mode}."
                )
                return
            self.manual_angle, self.manual_pwm = float(parts[1]), int(float(parts[2]))
        if target in ("both", "esp32"):
            self.send_esp(command)
        if target in ("both", "stm32"):
            self.send_stm(command)
        self.last_command_time = time.monotonic()

    def control_tick(self) -> None:
        now = time.monotonic()
        self._flush_pidw_queue()
        if self.mode == "AUTO":
            self.autonomous_tick(now)
        elif (
            self.mode in TWIST_STREAM_MODES
            and now - self.last_command_time > 0.6
            and not self.manual_loop_override
        ):
            # While the operator holds the wheels in the calibration tab, don't
            # zero them just because no fresh /cmd_vel arrived.
            self.heading_hold.release()
            self.command_wheel_rpm(0.0, 0.0, 0.0, "MANUAL")
            self.send_esp("MOTION_HINT,0,0,0")

    def heartbeat(self) -> None:
        self.send_stm("HB")
        # Re-send while Nav2 is starting so its lifecycle controller receives
        # the current PWM-derived speed envelope even if the slider changed
        # before the speed-limit subscription was created.
        self.publish_nav2_speed_limit()
        now = time.monotonic()
        # The Pi deliberately disables the MCU loop during its safe serial
        # initialization. If that happens after laptop startup, the host's
        # pid_enabled flag can remain True while the actual STM32 reports 0.
        # Reconcile from fresh MCU telemetry during an active, recently-issued
        # MANUAL/NAV command; never enable the loop while stopped or on stale
        # feedback.
        stm_pid = self.stm_telemetry.get("pid_enabled")
        stm_fresh = self.last_stm_time > 0.0 and now - self.last_stm_time <= 1.5
        command_fresh = now - self.last_command_time <= 0.6
        active_mode = self.mode in TWIST_STREAM_MODES
        active_command = any(abs(value) > 1e-4 for value in self.last_wheel_command[:3])
        try:
            pid_lost = stm_pid is not None and int(stm_pid) == 0
            safety_clear = int(self.stm_telemetry.get("safety_stop", 1)) == 0
            stm_link_ok = int(self.stm_telemetry.get("link_ok", 0)) == 1
        except (TypeError, ValueError, OverflowError):
            pid_lost = safety_clear = stm_link_ok = False
        if (
            self.pid_enabled and stm_fresh and pid_lost
            and active_mode and command_fresh and active_command
            and safety_clear and stm_link_ok
            and now - self.last_pid_reassert_time >= 1.0
        ):
            self.send_stm("PIDEN,1")
            limit = (
                self.manual_pwm_limit
                if self.mode in MANUAL_ENVELOPE_MODES
                else self.nav_pwm_limit
            )
            vx, vy, wz, _ = self.last_wheel_command
            self.command_wheel_rpm(
                vx, vy, wz, "MANUAL", output_pwm_limit=limit
            )
            self.last_pid_reassert_time = now
            self.get_logger().warning(
                "STM32 telemetry reported PID=0 while the active laptop controller "
                "expects PID=1; re-enabled PID and replayed the current capped wheel command."
            )
        if now - self.last_motor_polarity_sync >= 2.0:
            self.send_stm("MOTORPOL4," + ",".join(map(str, self.motor_polarity)))
            # Keep the Pi's RPM4-relay polarity fresh too: a gateway restart
            # resets the Pi-side signs, and the relay must never run with
            # signs that disagree with this controller's odometry.
            self.publish_encoder_polarity()
            self.last_motor_polarity_sync = now
        if now - self.last_wheel_pid_sync >= 2.0:
            # The STM32 forgets its PID gains on restart, so keep *checking*
            # every 2 s — but only push when the live gains actually differ
            # from the desired config.  The old blind resend reset the
            # firmware integral + previousError every 2 s (derivative kick +
            # integral sawtooth): rpm stdev jumped 4 -> 10-30 and the wheels
            # no longer covered equal distances.
            self.last_wheel_pid_sync = now
            if self._stm_gains_out_of_sync():
                self.sync_wheel_pid()
        if now - self.last_trim_sync >= 2.0 and not self.manual_loop_override:
            self.sync_trim()
        if now - self.last_vehicle_sync >= 2.0:
            command = "VEH,{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}".format(
                self.vehicle.wheel_diameter_m * 1000.0,
                self.vehicle.wheelbase_m * 1000.0,
                self.vehicle.track_width_m * 1000.0,
                self.vehicle.encoder_ppr_motor,
                self.vehicle.gear_ratio,
                self.vehicle.max_motor_rpm,
            )
            self.send_esp(command)
            self.send_stm(command)
            cpr = ",".join(f"{value:.3f}" for value in self.vehicle.encoder_counts_per_wheel_rev)
            self.send_esp(f"CPR4,{cpr}")
            self.last_vehicle_sync = now

    def check_publisher_health(self) -> None:
        """Warn when a second node competes for our fused inputs.

        Two ``/imu/data`` (or ``/odom``) publishers silently corrupt the EKF:
        the filter balances two contradictory headings and yaw jumps by up to
        180 deg during rotation even though each individual source is smooth.
        This makes that failure mode impossible to miss.
        """
        for topic in ("/imu/data", "/odom"):
            try:
                publishers = self.get_publishers_info_by_topic(topic)
                count = len(publishers)
            except Exception:
                continue
            if count > 1:
                owners = sorted({
                    f"{endpoint.node_namespace.rstrip('/')}/{endpoint.node_name}"
                    for endpoint in publishers
                })
                self.get_logger().warning(
                    f"Phát hiện {count} publisher trên {topic} - nguồn trùng sẽ làm "
                    "nhiễu YAW/pose. Node nguồn: " + ", ".join(owners)
                    + ". Tắt phiên launch dư để chỉ còn một nguồn.",
                    throttle_duration_sec=10.0,
                )

    def publish_status(self) -> None:
        status = dict(self.hardware_status)
        now = time.monotonic()
        scan_age = None if not self.last_scan_time else round(now - self.last_scan_time, 3)
        # Tuoi cua link serial do CHINH may laptop do, khong lay tu payload cua
        # Pi.  Ly do: Pi chi bao "serial port dang mo" (esp32_connected) va
        # tuoi do no do o ben Pi - khi duong TUN qua Wi-Fi bi nghen, may laptop
        # nhan frame muon chung va gia tri do da cu.  Do lai o day moi phan
        # anh dung: ESP32/STM32 co that su con "song" hay khong.
        esp_age = None if not self.last_esp_time else round(now - self.last_esp_time, 3)
        stm_age = None if not self.last_stm_time else round(now - self.last_stm_time, 3)
        status.update({
            "src": "laptop_controller", "algorithm_host": "ubuntu_laptop",
            "mode": self.mode, "protocol_errors": self.protocol_errors,
            "command_source": self.last_wheel_command[3],
            "requested_twist": [
                round(value, 4) for value in self.last_wheel_command[:3]
            ],
            "target_wheel_rpm": [round(value, 2) for value in self.target_rpm],
            "lidar_age_s": scan_age, "lidar_cm": self.lidar_cm,
            # Raw scans can arrive while their odom->laser transform is still
            # unavailable. This separate age only advances after a scan has
            # passed the exact-time TF check and was published to /scan/local.
            "slam_scan_age_s": None
            if not self.last_nav_scan_time
            else round(now - self.last_nav_scan_time, 3),
            "esp32_age_s": esp_age,
            "stm32_age_s": stm_age,
            # True chi khi machine vua nhan frame raw tu board do.  Day la
            # nguon su that cho dong ONLINE/OFFLINE tren dashboard.
            "esp32_connected": esp_age is not None and esp_age < LINK_FRESH_TIMEOUT_S,
            "stm32_connected": stm_age is not None and stm_age < LINK_FRESH_TIMEOUT_S,
            # Giu nguyen gia tri cua Pi de hien thi them (cong serial port).
            "esp32_port_open": self.hardware_status.get("esp32_connected"),
            "stm32_port_open": self.hardware_status.get("stm32_connected"),
            "esp32_error": self.hardware_status.get("esp32_error", ""),
            "stm32_error": self.hardware_status.get("stm32_error", ""),
            "imu_age_s": None if not self.last_imu_time else round(time.monotonic() - self.last_imu_time, 3),
            "imu_filter_owner": "imu_filter_madgwick+robot_localization",
            "imu_yaw_held": self.imu_ekf_yaw_gated,
            "encoder_odometry_stale": self.encoder_stale_active,
            "encoder_timing_valid": self.encoder_timing_valid,
            "encoder_motion_gap_count": self.encoder_motion_gap_count,
            "imu_publishers": self.count_publishers("/imu/data"),
            "imu_gyro_z_rad_s": round(self.imu_gyro_z, 5),
            "imu_dynamic_accel_mps2": round(self.last_imu_dynamic_accel, 4),
            "scan_deskew_enabled": self.scan_deskew_enabled,
            "scan_deskew_applied": bool(self.scan_deskew_status.get("applied")),
            "scan_deskew_reason": self.scan_deskew_status.get("reason", ""),
            "scan_deskew_yaw_span_rad": round(
                float(self.scan_deskew_status.get("yaw_span_rad", 0.0)), 4
            ),
            "scan_deskew_valid_ratio": round(
                float(self.scan_deskew_status.get("valid_ratio", 1.0)), 3
            ),
            # Motion validator: distinguishes real travel from wheels spinning
            # in place, and reports when the encoder twist was gated.
            "motion_state": self.motion.state,
            "motion_moving": self.motion.moving,
            "motion_slip": self.motion.slip,
            "motion_reason": self.motion.reason,
            "odom_gated": self.motion.gated,
            "motion_guard_enabled": self.motion_validator.enabled,
            "motion_guard_manual_only": self.motion_validator.manual_only,
            "body_speed_mps": round(math.hypot(self.body_vx, self.body_vy), 4),
            "path_source": "lidar_slam_pose",
            "lidar_pose_age_s": None if not self.last_slam_pose_receipt else round(time.monotonic() - self.last_slam_pose_receipt, 3),
            "odom_source": "/odom_raw",
            # Heading hold (IMU-yaw feedback) and the encoder-driven trim
            # calibration, both surfaced so the dashboard can show what the
            # correction loops are doing.
            "heading_hold_enabled": self.heading_hold_enabled,
            "heading_hold_engaged": self.heading_hold.engaged,
            "heading_hold_target_deg": None
            if self.heading_hold.target_yaw is None
            else round(math.degrees(self.heading_hold.target_yaw), 1),
            "imu_yaw_deg": None
            if not self.last_imu_yaw_time
            else round(math.degrees(self.imu_yaw_rad), 1),
            "pid_enabled": self.pid_enabled,
            "closed_loop_auto": self.auto_pid_applied,
            "rpm_feedback_relay": "pi_local" if self.pi_relays_rpm else "laptop_wifi",
            "wheel_trim": list(self.trim_learner.trim),
            "wheel_trim_relative_error": self.trim_learner.relative_error,
            "ik_target_rpm": [round(value, 3) for value in self.target_rpm],
            "max_motor_rpm": self.vehicle.max_motor_rpm,
        })
        self.status_pub.publish(String(data=json.dumps(status, separators=(",", ":"))))

    def destroy_node(self):
        if self.context.ok():
            try:
                self.send_stm("STOP")
                self.send_esp("STOP")
            except Exception:
                # SIGINT may invalidate the ROS context before this cleanup
                # hook runs; hardware watchdogs still enforce STOP if the
                # final best-effort ROS publish can no longer be sent.
                pass
        return super().destroy_node()


def _other_controller_processes() -> list[int]:
    """PIDs of other robot_controller instances running on this machine.

    Two controllers on the same robot are never intentional: both publish
    commands to ``/robot/bridge/{esp32,stm32}/tx`` and both publish an
    odometry source, so the robot receives two different commands at once
    (it spins on its own) and the dashboard link indicator flaps between
    ON and OFF as the two status publishers alternate.
    """
    own_pid = os.getpid()
    own_group = os.getpgrp()
    marker = "mecanum_robot/lib/mecanum_robot/controller"
    found: list[int] = []
    for entry in FilePath("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == own_pid:
            continue
        try:
            command = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if marker not in command:
            continue
        try:
            group = os.getpgid(pid)
        except (ProcessLookupError, PermissionError):
            continue
        if group == own_group:
            continue
        found.append(pid)
    return found


def main(args=None):
    duplicates = _other_controller_processes()
    if duplicates:
        print(
            "PHÁT HIỆN robot_controller khác đang chạy (PID "
            f"{duplicates}).\n"
            "Hai controller cùng điều khiển robot sẽ làm robot tự quay lung tung "
            "và trạng thái ESP32/STM32 nhấp nháy.\n"
            "Hãy đóng phiên cũ (hoặc chạy lại app.py để nó dọn sạch) rồi thử lại.",
            file=sys.stderr,
        )
        return 4
    rclpy.init(args=args)
    node = LaptopController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    main()
