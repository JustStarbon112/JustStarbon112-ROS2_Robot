import hashlib
import os
import json
import yaml
import cv2
import numpy as np
import math
import signal
import subprocess
import time
import shlex
import shutil
import tempfile
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional

from lifecycle_msgs.msg import Transition
from PyQt5.QtCore import QEvent, Qt, QProcess, QTimer, QRectF, QPointF, QThread, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap, QPainter, QTransform, QColor, QPen, QBrush, QPainterPath, QPolygonF, QFont
from PyQt5.QtWidgets import (
    QComboBox,
    QAbstractItemView,
    QAbstractSpinBox,
    QTextEdit,
    QApplication,
    QCheckBox,
    QDoubleSpinBox,
    QDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSplitter,
    QFrame,
    QInputDialog,
    QSpinBox,
    QStatusBar,
    QStackedWidget,
    QTabWidget,
    QTextBrowser,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)
from ament_index_python.packages import get_package_share_directory

from .ros_bridge import DashboardRosNode
from .report_tab import ReportTabMixin
from . import ui_theme
from . import sas_map_editor
from .ui_theme import hint, set_role
from .ui_widgets import CameraView, UiLagProbe
from .map_cleanup import (OCCUPIED, SLAM_FREE_THRESH, CleanupParams, auto_clean, classes_from_gray,
                          describe_report, dominant_wall_angle, gray_from_classes, remove_single_cell_noise,
                          slam_unknown_misread, snap_angle, wall_segments)
from .http_mjpeg_camera import HttpMjpegCamera
from .camera_lidar_autocal import optical_from_laser, preferred_calibration_path
from .camera_lidar_fusion import (
    load_calibration,
    resolve_calibration_path,
    load_extrinsic,
    make_overlay,
    overlay_dots,
    pair_scan_to_frame,
    project_laser_points,
    scan_to_laser_points,
)
from .costmap_palette import costmap_cost_rgb
from .map_normalizer import normalize_saved_map, preview_normalize_saved_map, write_normalized_map_preview
from .map_cleanup_v2 import CleanV2Params, clean_nav2_map_v2, describe_clean_v2
from .map_quality import describe_thickness, diff_rgb, measure_map
from .map_coords import MapMeta, cell_to_world, world_to_cell
from .costmap_preview import (
    OFFLINE_LABEL,
    PREVIEW_MODES,
    CostmapParams,
    costmap_inflation_values,
    costmap_resolutions,
    build_preview_grid,
    costmap_cells,
    costmap_param_mismatches,
    costmap_preset_names,
    build_cost_grid,
    gradient_collapses_early,
    load_costmap_params,
    narrow_gaps,
    preview_stats,
    probe_cost,
    render_cost_grid,
    render_costmap_target,
    suggest_cost_scaling,
    validate_costmap_config,
    _fill_small_classes,
    traversable_area_report,
)
from .dds_health import WORKSPACE as DDS_WORKSPACE, hardware_dds_report
from .virtual_geometry import VirtualGeometryError, VirtualGeometryStore
from .control_logic import (
    MANUAL_PWM_MIN,
    MANUAL_PWM_MAX,
    pwm_fraction,
    pwm_to_rpm,
    keyboard_motion_angle,
    parse_wheel_pid,
    serial_link_is_fresh,
    wheel_pid_command,
)
from .motion_test import (
    PlannedAttempt,
    TestPoint,
    TestResult,
    build_attempt_plan,
    min_scan_range,
    odom_drift_m,
    pose_error,
    summarize_results,
)
from .encoder_store import (
    DEFAULT_ENCODER_CPR,
    delete_encoder_cpr,
    load_encoder_cpr,
    save_encoder_cpr,
    validate_encoder_cpr,
)
from .kinematics import (
    angle_pwm_to_twist,
    body_to_wheel_rpm,
    mass_limited_twist,
    rpm_to_mps,
)
from .motor_polarity_store import DEFAULT_MOTOR_POLARITY, load_motor_polarity
# Two gamepad paths are exposed in the UI: Windows -> UDP (Bluetooth or
# USB/Type-C plugged into Windows) and a direct USB/Type-C joy_node.
from .wsl_gamepad import (
    DEFAULT_UDP_PORT,
    find_sender_path,
    is_wsl,
    sender_command,
    sender_hosts,
    to_windows_path,
    windows_python,
)


WHEELS = ("FL", "FR", "RL", "RR")


# ADR-050: trần tốc độ lái tay khi SLAM đang vẽ map (PWM 130 ≈ 39 rpm ≈ 0.16 m/s).
MAPPING_PWM_CAP = 130

# 2026-11-22 — tham số "Làm sạch cho Nav2" lưu/khôi phục được (file riêng, có .bak).
CLEANUP_CONFIG_PATH = Path.home() / ".config" / "mecanum_robot" / "nav2_cleanup.yaml"

# ADR-087 — danh sách node lifecycle phải khớp 2 file launch_stack. Nav2 Humble
# không khai báo tham số `service_timeout`, nên autostart có thể kẹt ở bước đầu;
# dashboard cần danh sách này để khôi phục bằng transition trực tiếp.
LOCALIZATION_LIFECYCLE_NODES = ("map_server", "amcl")
# ADR-148/149: first pass at 60 s (ADR-128), then retries ≥ one full pass (≤ 90 s) apart.
NAVIGATION_RECOVERY_DELAYS_MS = (60000, 150000, 240000, 330000, 420000)
NAVIGATION_RECOVERY_MAX_ATTEMPTS = 5


def navigation_recovery_targets(failed) -> tuple:
    """ADR-149: retry passes only touch nodes the previous pass left inactive, in Nav2 order.

    Each get_state costs seconds when DDS replies are slow; re-checking nodes that are already
    ACTIVE delayed collision_monitor until the user gave up (log 19:23)."""
    wanted = set(failed or ())
    targets = tuple(n for n in NAVIGATION_LIFECYCLE_NODES if n in wanted)
    return targets or NAVIGATION_LIFECYCLE_NODES


def lifecycle_recovery_budget_s(node_count: int) -> float:
    """ADR-148: recovery deadline ~10 s per node, at least 18 s, at most 90 s."""
    return float(min(90.0, max(18.0, 10.0 * int(node_count))))


NAVIGATION_LIFECYCLE_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
    # ADR-090: collision_monitor có lifecycle manager riêng và hay kẹt configure
    # cùng nhịp với nav manager (log 20:24). Đưa vào cùng danh sách fallback.
    "collision_monitor",
)

# ADR-090: state id theo lifecycle_msgs/State. Giữ dạng text để log/assert cũ.
LIFECYCLE_STATE_NAMES = {
    1: "unconfigured", 2: "inactive", 3: "active", 4: "finalized",
    10: "configuring", 11: "activating", 12: "deactivating",
    13: "cleaningup", 14: "shuttingdown", 15: "errorprocessing",
}


def load_nav2_cleanup_params() -> CleanV2Params:
    base = CleanV2Params()
    try:
        doc = yaml.safe_load(CLEANUP_CONFIG_PATH.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        return base
    if not isinstance(doc, dict):
        return base
    allowed = set(base.as_dict())
    try:
        return CleanV2Params(**{k: v for k, v in doc.items() if k in allowed})
    except TypeError:
        return base


def save_nav2_cleanup_params(params: CleanV2Params) -> None:
    CLEANUP_CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    if CLEANUP_CONFIG_PATH.exists():
        shutil.copy2(CLEANUP_CONFIG_PATH, CLEANUP_CONFIG_PATH.with_suffix(".yaml.bak"))
    tmp = CLEANUP_CONFIG_PATH.with_suffix(".yaml.tmp")
    tmp.write_text(yaml.safe_dump(params.as_dict(), sort_keys=False, allow_unicode=True),
                   encoding="utf-8")
    tmp.replace(CLEANUP_CONFIG_PATH)


class CameraHealthProbe(QThread):
    """Check the Windows portproxy/gateway without blocking the Qt event loop."""

    result_ready = pyqtSignal(str, bool)

    def run(self):
        try:
            from mecanum_robot.portproxy_check import tcp_open, windows_gateway
            gw = windows_gateway()
            if not gw:
                self.result_ready.emit(
                    "Khong xac dinh gateway WSL; kiem tra file GatewayFile.", False)
                return
            ok = bool(tcp_open(gw, 8080, timeout=1.0))
            state = "OK" if ok else "chua mo (can chay installer PowerShell admin)"
            self.result_ready.emit(f"Gateway {gw}:8080 {state}", ok)
        except Exception as exc:  # noqa: BLE001 - probe must never crash the UI
            self.result_ready.emit(f"Loi kiem tra camera: {exc}", False)


class DDSHealthProbe(QThread):
    """Probe DDS Pi hardware without blocking Qt."""

    result_ready = pyqtSignal(str, bool)

    def run(self):
        try:
            endpoint = os.environ.get("MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812").strip()
            report = hardware_dds_report(endpoint, DDS_WORKSPACE, imu_timeout_s=5.0)
            failed = [name for name, ok in report.items() if not ok]
            if not failed:
                self.result_ready.emit("DDS Pi: CÓ dữ liệu (ESP32/STM32, LiDAR, IMU)", True)
            else:
                self.result_ready.emit("DDS Pi: chưa thấy " + ", ".join(failed), False)
        except Exception as exc:  # noqa: BLE001
            self.result_ready.emit(f"Loi kiem tra DDS: {exc}", False)


class CameraLidarFusionWorker(QThread):
    overlay_ready = pyqtSignal(QImage, dict)

    def __init__(self, dashboard, calibration_path, extrinsic_path, settings=None, parent=None):
        super().__init__(parent)
        self.dashboard = dashboard
        self.calibration_path = calibration_path
        self.extrinsic_path = extrinsic_path
        self.settings = settings or {}
        self._last_sequence = -1
        self._last_status = "FUSION_OFF"
        self._last_processed_monotonic = None
        self.enabled_event = threading.Event()

    def run(self):
        while not self.isInterruptionRequested():
            if not self.enabled_event.is_set():
                self._emit_status("FUSION_OFF")
                self.msleep(200)
                continue
            camera = self.dashboard.camera_stream
            sample = camera.latest_frame_snapshot() if camera is not None else None
            scans = self.dashboard.ros.latest_fusion_scan()
            if sample is None:
                self._emit_status("WAITING_CAMERA")
                self.msleep(200)
                continue
            frame, sequence, received_wall_s, received_mono = sample
            if sequence == self._last_sequence:
                self.msleep(100)
                continue
            self._last_sequence = sequence
            pairing = self.settings.get("pairing", {})
            if time.monotonic() - received_mono > float(pairing.get("maximum_frame_age_s", 0.7)):
                self._emit_status("STALE_CAMERA")
                self.msleep(100)
                continue
            try:
                # Operator calibration in ~/.config/mecanum_robot wins over the
                # packaged default and is re-read every frame, so a fresh
                # calibration shows up without restarting the app (ADR-013).
                width, height, K, D, reprojection_error = load_calibration(
                    preferred_calibration_path(self.calibration_path))
                camera_xyz, camera_rpy = load_extrinsic(preferred_calibration_path(self.extrinsic_path))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self._emit_status(str(exc).split(":", 1)[0], detail=str(exc))
                self.msleep(200)
                continue
            if frame.width() != width or frame.height() != height:
                self._emit_status("WAITING_CALIBRATION", detail="Resolution differs from calibrated image")
                self.msleep(200)
                continue
            scan, delta = pair_scan_to_frame(received_wall_s, scans,
                                             float(pairing.get("maximum_pair_time_difference_s", 0.20)),
                                             float(pairing.get("maximum_scan_age_s", 0.50)),
                                             now_wall_s=time.time())
            if scan is None:
                self._emit_status("WAITING_LIDAR_OR_TIME", delta_s=delta)
                self.msleep(100)
                continue
            try:
                points = scan_to_laser_points(scan)
                # base_link <- laser comes from the always-present URDF; the
                # camera pose comes from the extrinsic YAML.
                T = optical_from_laser(camera_xyz, camera_rpy, self.dashboard._laser_in_base())
                projected = project_laser_points(points, T, K, D, width, height)
                colors = self.settings.get("distance_color", {})
                # Chỉ gửi chấm; dashboard vẽ lên mỗi khung camera mới (không hiển thị ảnh overlay 5 Hz cũ ⇒ hết giật).
                dots = overlay_dots(projected, float(colors.get("minimum_m", 0.2)),
                                    float(colors.get("maximum_m", 4.0)))
            except Exception as exc:  # TF lookup may wait until the static frames enter its buffer.
                self._emit_status("WAITING_TF", detail=str(exc))
                self.msleep(200)
                continue
            now_mono = time.monotonic()
            fps = (0.0 if self._last_processed_monotonic is None else
                   1.0 / max(1e-6, now_mono - self._last_processed_monotonic))
            self._last_processed_monotonic = now_mono
            self.overlay_ready.emit(QImage(), {
                "status": "FUSION_OK",
                "dots": dots,
                "image_size": (width, height),
                "points": len(projected),
                "delta_s": delta,
                "reprojection_error": reprojection_error,
                "processing_fps": fps,
            })
            self.msleep(max(20, int(1000.0 / max(0.1, float(self.settings.get("processing_rate_hz", 5.0))))))

    def _emit_status(self, status, **extra):
        if status == self._last_status and not extra:
            return
        self._last_status = status
        self.overlay_ready.emit(QImage(), {"status": status, **extra})


def default_camera_stream_url() -> str:
    configured = os.environ.get("MECANUM_CAMERA_URL", "").strip()
    if configured:
        return configured
    # WSL2 NAT cannot route directly to the Windows-hosted Pi subnet. The
    # installer exposes Pi:8080 on WSL's Windows gateway; keep MJPEG off tun0.
    try:
        route = subprocess.run(
            ["ip", "-4", "route", "show", "default"],
            capture_output=True,
            text=True,
            timeout=1.0,
            check=False,
        )
        fields = route.stdout.split()
        if route.returncode == 0 and "via" in fields:
            gateway = fields[fields.index("via") + 1]
            return f"http://{gateway}:8080/stream"
    except (OSError, subprocess.SubprocessError, IndexError):
        pass
    return "http://192.168.137.67:8080/stream"


PWM_OPERATIONAL_MIN = 100
PWM_OPERATIONAL_MAX = 200
PWM_MANUAL_MAX = MANUAL_PWM_MAX   # ADR-039: 200 (≈ 60 rpm); 100 ≈ 30 rpm
NAV_PWM_OPERATIONAL_MIN = 100   # ADR-039: thanh Nav2 riêng 100–200
PWM_MANUAL_DEFAULT = MANUAL_PWM_MIN
PWM_AUTO_DEFAULT = 130
PWM_REVERSE_DEFAULT = 115


def readonly_item(value="-") -> QTableWidgetItem:
    item = QTableWidgetItem(str(value))
    item.setTextAlignment(Qt.AlignCenter)
    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
    return item



# Canvas bản đồ Nav2 dùng chung giữa dashboard và Costmap Studio.
from mecanum_robot.dashboard_map.map_view import RouteMapView  # noqa: E402

class ResponsiveSplitter(QSplitter):
    """Camera | bản đồ cạnh nhau khi đủ rộng; xếp dọc (camera trên, bản đồ dưới) khi hẹp
    (dashboard thường chiếm nửa màn hình cạnh RViz). Chỉ đổi hướng khi vượt ngưỡng → không giật."""

    WIDE_PX = 900

    def resizeEvent(self, event):  # noqa: N802 (Qt API)
        wanted = Qt.Horizontal if event.size().width() >= self.WIDE_PX else Qt.Vertical
        if self.orientation() != wanted:
            self.setOrientation(wanted)
            total = event.size().width() if wanted == Qt.Horizontal else event.size().height()
            self.setSizes([total // 2, total - total // 2])
        super().resizeEvent(event)


# A safety-stop is counted as a collision/obstacle event only when the live
# LiDAR also shows an obstacle inside this distance.  A gateway/link safety
# stop with clear LiDAR must not be reported as a collision.
MOTION_COLLISION_CLEARANCE_M = 0.35
MOTION_RETRY_SAME_POINT = 2          # vòng lặp: goal lỗi ⇒ thử lại chính điểm đó tối đa 2 lần rồi dừng an toàn


class MotionChart(QWidget):
    """Small dependency-free chart for the motion-test tab.

    Three bar series are used for the attempt/success/collision view; one
    series is used for the latency/clearance line views.  Keeping this local
    avoids adding QtCharts to the deployment.
    """

    COLORS = ("#1565c0", "#2e7d32", "#c62828", "#ef6c00")

    def __init__(self, parent=None):
        super().__init__(parent)
        self._title = ""
        self._labels = []
        self._series = []
        self._line = False
        self.setMinimumHeight(260)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def set_data(self, title, labels, series, line=False):
        self._title = str(title)
        self._labels = [str(label) for label in labels]
        self._series = [
            (str(name), [float(value) for value in values], str(color))
            for name, values, color in series
        ]
        self._line = bool(line)
        self.update()

    @staticmethod
    def _fmt(value):
        if abs(value - round(value)) < 1e-9:
            return f"{int(round(value))}"
        return f"{value:.2f}"

    def paintEvent(self, _event):  # noqa: N802 - Qt API
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#ffffff"))
        painter.setPen(QColor("#263238"))
        title_font = QFont(self.font())
        title_font.setPointSize(max(9, title_font.pointSize() + 1))
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.drawText(QRectF(8, 4, max(0, self.width() - 16), 24),
                         Qt.AlignLeft | Qt.AlignVCenter, self._title)

        if not self._labels or not self._series:
            painter.setPen(QColor("#78909c"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Chưa có dữ liệu")
            return

        plot = QRectF(54, 38, max(10, self.width() - 72),
                      max(10, self.height() - 88))
        values = [
            value
            for _name, series_values, _color in self._series
            for value in series_values
            if math.isfinite(value)
        ]
        y_max = max(values) if values else 0.0
        if y_max <= 0.0:
            y_max = 1.0
        y_max *= 1.15

        # Grid + y labels.
        grid_font = QFont(self.font())
        grid_font.setPointSize(max(7, grid_font.pointSize() - 1))
        painter.setFont(grid_font)
        for step in range(5):
            ratio = step / 4.0
            y = plot.bottom() - ratio * plot.height()
            painter.setPen(QPen(QColor("#e0e6ea"), 1))
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            painter.setPen(QColor("#607d8b"))
            painter.drawText(QRectF(0, y - 8, plot.left() - 6, 16),
                             Qt.AlignRight | Qt.AlignVCenter,
                             self._fmt(y_max * ratio))
        painter.setPen(QPen(QColor("#78909c"), 1))
        painter.drawLine(plot.bottomLeft(), plot.bottomRight())
        painter.drawLine(plot.bottomLeft(), plot.topLeft())

        count = len(self._labels)
        if count == 0:
            return
        if self._line:
            for series_index, (_name, series_values, color) in enumerate(self._series):
                points = []
                for index, value in enumerate(series_values[:count]):
                    x = plot.left() + (index + 0.5) * plot.width() / count
                    y = plot.bottom() - max(0.0, value) / y_max * plot.height()
                    points.append(QPointF(x, y))
                if not points:
                    continue
                painter.setPen(QPen(QColor(color), 2))
                painter.setBrush(Qt.NoBrush)
                for first, second in zip(points, points[1:]):
                    painter.drawLine(first, second)
                painter.setBrush(QColor(color))
                for point in points:
                    painter.drawEllipse(point, 3.5, 3.5)
        else:
            group_width = plot.width() / count
            visible_series = max(1, len(self._series))
            bar_width = max(2.0, min(30.0, group_width * 0.72 / visible_series))
            group_span = bar_width * visible_series
            for index, label in enumerate(self._labels):
                group_center = plot.left() + (index + 0.5) * group_width
                left = group_center - group_span / 2.0
                for series_index, (_name, series_values, color) in enumerate(self._series):
                    value = series_values[index] if index < len(series_values) else 0.0
                    height = max(0.0, value) / y_max * plot.height()
                    bar = QRectF(left + series_index * bar_width,
                                 plot.bottom() - height,
                                 max(1.0, bar_width - 1.5), height)
                    painter.fillRect(bar, QColor(color))
                painter.setPen(QColor("#455a64"))
                painter.drawText(QRectF(group_center - group_width / 2.0,
                                       plot.bottom() + 5, group_width, 20),
                                 Qt.AlignHCenter | Qt.AlignTop, label)

        # Legend at the top-right.
        legend_font = QFont(self.font())
        legend_font.setPointSize(max(7, legend_font.pointSize() - 1))
        painter.setFont(legend_font)
        legend_x = max(plot.left(), self.width() - 250)
        for index, (name, _series_values, color) in enumerate(self._series):
            y = 16 + index * 15
            painter.fillRect(QRectF(legend_x, y - 5, 10, 10), QColor(color))
            painter.setPen(QColor("#455a64"))
            painter.drawText(QRectF(legend_x + 14, y - 9, 220, 18),
                             Qt.AlignLeft | Qt.AlignVCenter, name)


class Dashboard(ReportTabMixin, QMainWindow):
    # ADR-088: worker chạy trong threading.Thread không có Qt event loop, nên
    # dùng signal (AutoConnection) để chuyển kết quả về UI thread thay vì
    # QTimer.singleShot gọi từ thread nền.
    lifecycle_recovery_done = pyqtSignal(str, list, list, object)
    # ADR-098: SAS HTTP server chạy thread nền; chỉ phát đường dẫn map.yaml
    # sang UI thread, không gọi ROS/khởi động node trong HTTP thread.
    sas_map_saved = pyqtSignal(str)

    def __init__(self, ros_node: DashboardRosNode):
        super().__init__()
        self.lifecycle_recovery_done.connect(self._on_lifecycle_recovery_done)
        self.sas_map_saved.connect(self._on_sas_map_saved)
        self.ros = ros_node
        self.latest_gateway_status: Dict = {}
        self.map_pose_received = False
        self.map_pose_last_received = 0.0
        self.latest_map_pose = None
        self.latest_stm_safety_stop = None
        self.nav2_pose_wait_deadline = None
        self.nav2_action_ready = False
        # ADR-128: a fresh navigation launch needs a full manager startup
        # window.  The old 25 s fallback fired while controller_server was
        # still configuring and raced the lifecycle manager.
        self.navigation_started_at = 0.0
        self._navigation_recovery_attempts = 0
        self.motion_test_active = False
        self.motion_test_plan = ()
        self.motion_test_plan_index = 0
        self.motion_test_points = []
        self.motion_test_results = []
        self.motion_test_current = None
        self.motion_test_safety_prev = None
        self.motion_loop_infinite = False
        self.motion_retry_count = 0
        self.motion_retries_total = 0
        self.setWindowTitle("Mecanum Robot — Realtime Control & Mapping")
        self.resize(1920, 1080)
        self.move(0, 0)
        self.setMinimumSize(900, 700)
        self.mode = "STOP"
        self.free_drive_mode = os.environ.get("MECANUM_FREE_DRIVE", "0") == "1"
        self.camera_stream = None
        self._fusion_overlay_image = None
        self.vehicle_fields: Dict[str, QDoubleSpinBox] = {}
        self.pid_fields: Dict[str, QDoubleSpinBox] = {}
        self.sensor_fields: Dict[str, List[QDoubleSpinBox]] = {}
        self.encoder_cpr_fields: Dict[str, QDoubleSpinBox] = {}
        self.motor_polarity_checks: Dict[str, QCheckBox] = {}
        self.encoder_cpr_dirty = False
        # Per-wheel speed PID (STM32 PIDW): {wheel: {"kp"/"ki"/"kd": field}}.
        # Mirrors firmware telemetry until the user edits a value.
        self.wheel_pid_fields: Dict[str, Dict[str, QDoubleSpinBox]] = {}
        self.wheel_pid_dirty = False
        self.trim_field: Optional[QSpinBox] = None
        # Retain hidden calibration state so telemetry handlers stay compatible
        # with existing controller commands while the calibration tab is absent.
        self.cal_pwm_fields: Dict[str, QSpinBox] = {}
        self.cal_rpm_targets: Dict[str, QDoubleSpinBox] = {}
        self.cal_rpm_labels: Dict[str, QLabel] = {}
        self.cal_pwm_active = False
        self.cal_speed_active = False
        self.pressed_directions = set()
        # Long-lived `ros2 launch` children owned by the dashboard (SLAM, AMCL,
        # Nav2, laptop joy). Each runs in its own session so we can signal the
        # whole launch tree without killing the GUI process itself.
        self.nav_processes: Dict[str, subprocess.Popen] = {}
        # ADR-093 — SAS Map Editor: server chỉ tồn tại khi người dùng bấm nút.
        self._sas_editor_server: Optional[sas_map_editor.MapEditorServer] = None
        # Keep one Windows sender only. Re-clicking the connect button must
        # never leave two devices streams racing each other over UDP.
        self.windows_sender_role = "windows_gamepad_sender"
        self.slam_odometry_degraded = False
        self.slam_encoder_gap_count_baseline = 0
        # A motion source is enabled only by its selected operating mode.
        # Start in STOP; MANUAL explicitly enables the gamepad.
        self.gamepad_enabled = False
        self.gamepad_command_last_sent = 0.0
        # The laptop controller can be respawned by launch after a transient
        # exception. It deliberately boots in STOP; reassert the dashboard's
        # selected ownership mode once fresh telemetry reports that mismatch.
        self.last_mode_reassert_at = 0.0

        root = QWidget()
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(8, 8, 8, 4)
        root_layout.setSpacing(8)
        root_layout.addWidget(self.build_header())
        self.tabs = QTabWidget()
        self.tabs.addTab(self.build_overview(), "Điều khiển && Camera")
        self.tabs.addTab(self.build_drivetrain(), "Encoder && Động cơ")
        self.nav_tab = self.build_navigation()
        self._link_overview_map_combo()
        self.tabs.addTab(self.nav_tab, "Bản đồ && Điều hướng")
        self.motion_test_tab = self.build_motion_test()
        self.tabs.addTab(self.motion_test_tab, "Kiểm thử && Báo cáo")
        self.tabs.addTab(self.build_configuration(), "Thông số xe")
        self.tabs.addTab(self.build_tuning(), "PID, PWM && Cảm biến")
        self.ai_tab = self.build_ai_assistant()
        self.tabs.addTab(self.ai_tab, "Trợ lý AI")
        self.tabs.currentChanged.connect(
            lambda _i: self.set_ai_yolo_view_active(self.tabs.currentWidget() is self.ai_tab))
        # ADR-099: MECANUM_AI=1 ⇒ AI/micro tự bật như trợ lý luôn trực; không
        # chuyển controller sang NL. Nếu node lên chậm, thử lại vài lần.
        self._ai_autostart_attempts = 0
        if os.environ.get("MECANUM_AI", "0") == "1" and os.environ.get("MECANUM_AI_ALWAYS_LISTEN", "1") != "0":
            QTimer.singleShot(1500, self._auto_start_ai_voice)
        self.update_manual_pwm_label(self.pwm_slider.value())
        self.update_inverse_kinematics_preview()
        root_layout.addWidget(self.tabs, 1)
        self.setCentralWidget(root)
        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage("Đang chờ ROS telemetry…")
        # Keep the "Cửa sổ 3D" button in sync when the operator closes the window by
        # hand. Created ONCE here.
        self.rviz_3d_timer = QTimer(self)
        self.rviz_3d_timer.setInterval(1500)
        self.rviz_3d_timer.timeout.connect(self._refresh_rviz_3d_button)
        self.rviz_3d_timer.start()
        QApplication.instance().installEventFilter(self)
        self.ros.signals.esp32.connect(self.update_esp32)
        self.ros.signals.stm32.connect(self.update_stm32)
        self.ros.signals.gateway.connect(self.update_gateway)
        self.ros.signals.rviz_initial_pose.connect(self.on_rviz_initial_pose)
        self.ros.signals.pose.connect(self.update_pose)
        self.ros.signals.imu.connect(self.update_imu)
        self.ros.signals.gamepad.connect(self.update_gamepad)
        self.ros.signals.navigation.connect(self.update_navigation)
        self.ros.signals.nav_goal_active.connect(self.update_nav_goal_active)
        self.ros.signals.nav2_ready.connect(self.update_nav2_ready)
        self.ros.signals.global_costmap.connect(self.update_global_costmap)
        self.ros.signals.global_plan.connect(self.update_global_plan)
        self.ros.signals.rviz_costmap_visibility.connect(self.on_rviz_costmap_visibility_status)
        self.ros.signals.ai_reply.connect(self.on_ai_reply)
        self.ros.signals.ai_action.connect(self.on_ai_action)
        self.ros.signals.ai_voice_state.connect(self.on_ai_voice_state)
        self.ros.signals.ai_voice_transcript.connect(self.on_ai_voice_transcript)
        self.ros.signals.mit_enable_request.connect(self.on_mit_enable_request)
        self.ros.signals.error.connect(self.statusBar().showMessage)
        self.normalized_map_timer = QTimer(self)
        self.normalized_map_timer.setInterval(250)
        self.normalized_map_timer.timeout.connect(self._refresh_normalized_map_visibility)
        self.normalized_map_timer.start()
        self.camera_refresh_timer = QTimer(self)
        self.camera_refresh_timer.setInterval(100)
        self.camera_refresh_timer.timeout.connect(self._refresh_camera_frame)
        self.camera_refresh_timer.start()
        # ADR-021: đo độ trễ vòng sự kiện GUI khi MECANUM_UI_PROFILE=1 (mặc định tắt).
        self.ui_lag_probe = UiLagProbe(self) if UiLagProbe.enabled() else None
        if self.ui_lag_probe is not None:
            self.ui_lag_probe.start()
        package_share = Path(get_package_share_directory("mecanum_robot"))
        fusion_config_path = package_share / "config" / "camera_lidar_fusion.yaml"
        fusion_config = yaml.safe_load(fusion_config_path.read_text(encoding="utf-8")) or {}
        fusion_paths = fusion_config.get("calibration", {})
        self.fusion_worker = CameraLidarFusionWorker(
            self,
            resolve_calibration_path(
                str(fusion_config_path), fusion_paths.get("intrinsics_file"),
                "camera_intrinsics.yaml",
            ),
            resolve_calibration_path(
                str(fusion_config_path), fusion_paths.get("extrinsics_file"),
                "camera_lidar_extrinsics.yaml",
            ),
            {**fusion_config.get("pairing", {}),
             "processing_rate_hz": fusion_config.get("processing_rate_hz", 5.0),
             "distance_color": {
                 "minimum_m": fusion_config.get("distance_color_min_m", 0.2),
                 "maximum_m": fusion_config.get("distance_color_max_m", 4.0),
             }},
            self,
        )
        self.fusion_worker.overlay_ready.connect(self.update_fusion_overlay)
        self.fusion_worker.start()
        # ADR-094 Phase 5: tab SLAM & Nav2 đã bỏ; chỉ giữ lại nạp tốc độ/PWM
        # và trạng thái teleop smoothing mặc định để ROS bridge không lệch.
        self.load_nav_speed_config()
        self.ros.set_slam_teleop_smoothing(
            os.environ.get("MECANUM_SLAM_TELEOP_SMOOTH", "0") == "1"
        )
        self.connect_camera_stream()
        self.statusBar().showMessage("Đang chờ ROS telemetry…")
        QApplication.instance().aboutToQuit.connect(self.stop_all_navigation)
        self.motion_timer = QTimer(self)
        self.motion_timer.setInterval(50)
        self.motion_timer.timeout.connect(self.repeat_motion)
        self.active_motion = None
        self.ik_limited_twist = (0.0, 0.0, 0.0)
        self.ik_last_update = time.monotonic()
        self.ik_auto_stop_timer = QTimer(self)
        self.ik_auto_stop_timer.setSingleShot(True)
        self.ik_auto_stop_timer.timeout.connect(self.stop_motion)

    def build_motion_test(self) -> QWidget:
        """Tab đo chất lượng Nav2 trên bản đồ chuẩn hóa đang chọn.

        The tab intentionally uses only Nav2/AMCL/odom/LiDAR data.  No AI,
        YOLO, or language-model result is used as a motion metric.
        """
        page = QWidget()
        page_layout = QVBoxLayout(page)
        page_layout.setContentsMargins(4, 4, 4, 4)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(8)
        scroll.setWidget(content)
        page_layout.addWidget(scroll)

        # --- status + controls -------------------------------------------------
        top = QFrame()
        top.setStyleSheet(
            "QFrame{background:#f7f9fb;border:1px solid #dce3e8;border-radius:6px;}"
        )
        top_row = QHBoxLayout(top)
        top_row.setContentsMargins(10, 6, 10, 6)
        self.motion_map_label = QLabel("Map: --")
        self.motion_map_label.setStyleSheet("font-weight:600;color:#263238")
        self.motion_nav_status = QLabel("Nav2: --")
        self.motion_amcl_status = QLabel("AMCL: --")
        for label in (self.motion_nav_status, self.motion_amcl_status):
            label.setStyleSheet("color:#546e7a")
        top_row.addWidget(self.motion_map_label, 2)
        top_row.addWidget(self.motion_nav_status)
        top_row.addWidget(self.motion_amcl_status)
        top_row.addStretch(1)
        self.motion_run_hint = QLabel("Chạy: ▶ Chạy vòng lặp ở tab Điều khiển (tự ghi số liệu)")
        self.motion_run_hint.setStyleSheet("color:#1565c0;font-weight:600")
        top_row.addWidget(self.motion_run_hint)
        self.stop_motion_test_button = QPushButton("DỪNG")
        set_role(self.stop_motion_test_button, "secondary")
        self.stop_motion_test_button.setEnabled(False)
        self.stop_motion_test_button.clicked.connect(
            lambda: self.stop_motion_test(message="Đã dừng kiểm thử/vòng lặp theo yêu cầu.")
        )
        top_row.addWidget(self.stop_motion_test_button)
        layout.addWidget(top)
        # Phiếu giao đề tài mục 5: bảng 5 chỉ tiêu (độ trễ, odometry/định vị, tránh vật cản, nhận diện, lệnh đúng).
        layout.addWidget(self.build_report_summary_box())

        # --- KPI cards ---------------------------------------------------------
        kpi_grid = QGridLayout()
        kpi_grid.setSpacing(8)

        def kpi_card(title):
            frame = QFrame()
            frame.setStyleSheet(
                "QFrame{background:#ffffff;border:1px solid #cfd8dc;border-radius:6px;}"
            )
            box = QVBoxLayout(frame)
            box.setContentsMargins(10, 6, 10, 6)
            caption = QLabel(title)
            caption.setStyleSheet("color:#607d8b;font-size:11px")
            value = QLabel("--")
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet("font-size:24px;font-weight:700;color:#263238")
            box.addWidget(caption)
            box.addWidget(value)
            return frame, value

        for column, (title, _key) in enumerate((
            ("Tổng lần thử", "attempts"),
            ("Hoàn thành nhiệm vụ", "completed"),
            ("Va chạm / dừng do vật cản", "collisions"),
            ("Tỷ lệ hoàn thành", "rate"),
        )):
            frame, value = kpi_card(title)
            kpi_grid.addWidget(frame, 0, column)
            if _key == "attempts":
                self.motion_attempts_value = value
            elif _key == "completed":
                self.motion_completed_value = value
            elif _key == "collisions":
                self.motion_collisions_value = value
                value.setToolTip(
                    "Đếm safety_stop khi LiDAR đồng thời thấy vật cản ≤ "
                    f"{MOTION_COLLISION_CLEARANCE_M:.2f} m. Robot không có bumper "
                    "nên đây không phải phép đo chạm vật lý."
                )
            else:
                self.motion_rate_value = value
        layout.addLayout(kpi_grid)

        # --- scenario + per-point results -------------------------------------
        scenario_split = QSplitter(Qt.Horizontal)
        scenario_split.setChildrenCollapsible(False)
        scenario_box = QGroupBox("Kịch bản điểm test (tự đồng bộ từ bản đồ)")
        scenario_layout = QVBoxLayout(scenario_box)
        self.motion_points_table = QTableWidget(0, 5)
        self.motion_points_table.setHorizontalHeaderLabels(
            ["Điểm", "X (m)", "Y (m)", "Theta (°)", "Số lần thử"]
        )
        self.motion_points_table.setMinimumHeight(150)
        self.motion_points_table.verticalHeader().setVisible(False)
        self.motion_points_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.motion_points_table.setEditTriggers(
            QAbstractItemView.DoubleClicked | QAbstractItemView.EditKeyPressed
        )
        self.motion_points_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        for column in range(1, 5):
            self.motion_points_table.horizontalHeader().setSectionResizeMode(
                column, QHeaderView.ResizeToContents
            )
        # Số lần đến = "Số vòng" ở hộp Bản đồ (tab Điều khiển) ⇒ ẩn cột cũ, bảng chỉ để xem.
        self.motion_points_table.setColumnHidden(4, True)
        self.motion_points_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        scenario_layout.addWidget(self.motion_points_table)
        self.motion_points_hint = QLabel(
            "Điểm lấy tự động từ <map>_destinations.json. Số lần đến mỗi điểm = Số vòng ở hộp Bản đồ."
        )
        hint(self.motion_points_hint)
        scenario_layout.addWidget(self.motion_points_hint)

        point_box = QGroupBox("Kết quả theo điểm")
        point_layout = QVBoxLayout(point_box)
        self.motion_point_results = QTableWidget(0, 7)
        self.motion_point_results.setHorizontalHeaderLabels(
            ["Điểm", "Thử", "Đạt", "Va chạm", "Tỷ lệ", "TB lỗi cuối", "Max lỗi cuối"]
        )
        self.motion_point_results.setMinimumHeight(150)
        self.motion_point_results.verticalHeader().setVisible(False)
        self.motion_point_results.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.motion_point_results.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.Stretch
        )
        for column in range(1, 7):
            self.motion_point_results.horizontalHeader().setSectionResizeMode(
                column, QHeaderView.ResizeToContents
            )
        point_layout.addWidget(self.motion_point_results)
        scenario_split.addWidget(scenario_box)
        scenario_split.addWidget(point_box)
        scenario_split.setSizes([420, 620])
        layout.addWidget(scenario_split)

        # --- pose error table --------------------------------------------------
        error_box = QGroupBox("Sai số định vị (tính trên các lần hoàn thành)")
        error_layout = QVBoxLayout(error_box)
        self.motion_error_table = QTableWidget(4, 5)
        self.motion_error_table.setHorizontalHeaderLabels(
            ["Đại lượng", "Mean", "Max", "Std", "Mean abs"]
        )
        self.motion_error_table.setMinimumHeight(175)
        self.motion_error_table.setToolTip(
            "Mean: trung bình có dấu · Max: giá trị tuyệt đối lớn nhất · "
            "Std: độ lệch chuẩn mẫu · Mean abs: trung bình trị tuyệt đối. "
            "Chỉ tính các lần hoàn thành."
        )
        self.motion_error_table.verticalHeader().setVisible(False)
        self.motion_error_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        for row, label in enumerate(("Trục X (m)", "Trục Y (m)", "Theta (°)", "Điểm cuối (m)")):
            item = QTableWidgetItem(label)
            item.setFlags(item.flags() & ~Qt.ItemIsEditable)
            self.motion_error_table.setItem(row, 0, item)
        self.motion_error_table.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.Stretch
        )
        for column in range(1, 5):
            self.motion_error_table.horizontalHeader().setSectionResizeMode(
                column, QHeaderView.Stretch
            )
        error_layout.addWidget(self.motion_error_table)
        self.motion_odom_label = QLabel("Odom drift: --")
        self.motion_odom_label.setStyleSheet("color:#455a64;font-weight:600")
        error_layout.addWidget(self.motion_odom_label)
        layout.addWidget(error_box)

        # --- safety + execution ------------------------------------------------
        safety_box = QGroupBox("An toàn && thực thi")
        safety_grid = QGridLayout(safety_box)
        safety_grid.setSpacing(8)

        def value_box(title):
            group = QGroupBox(title)
            group_layout = QVBoxLayout(group)
            value = QLabel("--")
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet("font-size:20px;font-weight:700;color:#263238")
            group_layout.addWidget(value)
            return group, value

        group, self.motion_clearance_value = value_box("Min LiDAR")
        safety_grid.addWidget(group, 0, 0)
        group, self.motion_latency_value = value_box("Thời gian tới đích TB / max")
        safety_grid.addWidget(group, 0, 1)
        group, self.motion_recoveries_value = value_box("Recoveries")
        safety_grid.addWidget(group, 0, 2)
        group, self.motion_failed_value = value_box("Goal lỗi")
        safety_grid.addWidget(group, 0, 3)
        layout.addWidget(safety_box)

        # --- chart -------------------------------------------------------------
        chart_box = QGroupBox("Biểu đồ")
        chart_layout = QVBoxLayout(chart_box)
        chart_tools = QHBoxLayout()
        self.motion_chart_combo = QComboBox()
        self.motion_chart_combo.addItem("Thử / Đạt / Va chạm", "attempts")
        self.motion_chart_combo.addItem("Sai số điểm cuối", "endpoint")
        self.motion_chart_combo.addItem("Thời gian tới đích", "latency")
        self.motion_chart_combo.addItem("Min LiDAR", "clearance")
        self.motion_chart_combo.currentIndexChanged.connect(self.refresh_motion_chart)
        chart_tools.addWidget(QLabel("Hiển thị:"))
        chart_tools.addWidget(self.motion_chart_combo)
        chart_tools.addStretch(1)
        hint_label = QLabel("Biểu đồ chỉ hiển thị để chụp báo cáo; không xuất file.")
        hint(hint_label)
        chart_tools.addWidget(hint_label)
        chart_layout.addLayout(chart_tools)
        self.motion_chart = MotionChart()
        chart_layout.addWidget(self.motion_chart)
        layout.addWidget(chart_box)

        # --- detail table ------------------------------------------------------
        detail_box = QGroupBox("Chi tiết từng lần")
        detail_layout = QVBoxLayout(detail_box)
        self.motion_detail_table = QTableWidget(0, 12)
        self.motion_detail_table.setHorizontalHeaderLabels([
            "Lần", "Điểm", "Kết quả", "X err (m)", "Y err (m)",
            "Theta err (°)", "Điểm cuối (m)", "Odom drift (m)",
            "Min LiDAR (m)", "Tới đích (s)", "Recoveries", "Va chạm",
        ])
        self.motion_detail_table.setMinimumHeight(190)
        self.motion_detail_table.verticalHeader().setVisible(False)
        self.motion_detail_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.motion_detail_table.horizontalHeader().setSectionResizeMode(
            1, QHeaderView.Stretch
        )
        for column in range(12):
            if column != 1:
                self.motion_detail_table.horizontalHeader().setSectionResizeMode(
                    column, QHeaderView.ResizeToContents
                )
        detail_layout.addWidget(self.motion_detail_table)
        layout.addWidget(detail_box)
        for box in self.build_report_detail_boxes():
            layout.addWidget(box)
        layout.addStretch(1)

        self.motion_status_timer = QTimer(self)
        self.motion_status_timer.setInterval(1000)
        self.motion_status_timer.timeout.connect(self._refresh_motion_test_status)
        self.motion_status_timer.start()
        self._motion_sample_timer = QTimer(self)
        self._motion_sample_timer.setInterval(100)
        self._motion_sample_timer.timeout.connect(self._motion_sample_live)
        self._refresh_motion_test_status()
        self.sync_motion_test_points(
            self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        )
        self._refresh_motion_results()
        return page

    def _refresh_motion_test_status(self) -> None:
        if not hasattr(self, "motion_map_label"):
            return
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        map_text = Path(str(map_path)).name if map_path else "--"
        self.motion_map_label.setText(f"Map: {map_text}")
        self.motion_nav_status.setText(
            "Nav2: READY" if self.nav2_action_ready else "Nav2: CHƯA SẴN SÀNG"
        )
        self.motion_amcl_status.setText(
            "AMCL: OK" if self._has_fresh_map_pose() else "AMCL: CHƯA CÓ POSE"
        )

    def _motion_value(self, label, value, suffix="", digits=2):
        if value is None:
            label.setText("--")
        else:
            label.setText(f"{float(value):.{digits}f}{suffix}")

    def sync_motion_test_points(self, map_path: Optional[str], items=None) -> None:
        """Mirror saved map destinations into the test-point table."""
        if not hasattr(self, "motion_points_table"):
            return
        if self.motion_test_active:
            # Changing/saving the map during a run would make the target and
            # the measured frame disagree.  Fail safe instead of silently
            # keeping the old point list.
            self.stop_motion_test(message="Đã dừng kiểm thử vì bản đồ/điểm đến thay đổi.")
            return
        if items is None:
            items = []
            if map_path:
                path = self._destination_file(map_path)
                try:
                    raw = json.loads(path.read_text(encoding="utf-8")) if path.exists() else []
                    items = raw if isinstance(raw, list) else []
                except (OSError, json.JSONDecodeError, TypeError, ValueError):
                    items = []
        previous = {}
        for row in range(self.motion_points_table.rowCount()):
            label_item = self.motion_points_table.item(row, 0)
            attempt_item = self.motion_points_table.item(row, 4)
            if label_item is None:
                continue
            try:
                previous[label_item.text()] = max(1, int(attempt_item.text()))
            except (AttributeError, TypeError, ValueError):
                previous[label_item.text()] = 3
        self.motion_points_table.setRowCount(0)
        for item in items:
            if not isinstance(item, dict):
                continue
            try:
                label = str(item.get("label", "")).strip()
                if not label:
                    continue
                x = float(item["x"])
                y = float(item["y"])
                theta = float(item.get("theta", 0.0))
            except (KeyError, TypeError, ValueError):
                continue
            row = self.motion_points_table.rowCount()
            self.motion_points_table.insertRow(row)
            for column, text in enumerate((
                label, f"{x:.2f}", f"{y:.2f}", f"{math.degrees(theta):.1f}",
                str(previous.get(label, 3)),
            )):
                cell = QTableWidgetItem(text)
                cell.setTextAlignment(Qt.AlignCenter)
                if column != 4:
                    cell.setFlags(cell.flags() & ~Qt.ItemIsEditable)
                self.motion_points_table.setItem(row, column, cell)
        if items:
            self.motion_points_hint.setText(
                f"Đã đồng bộ {self.motion_points_table.rowCount()} điểm từ bản đồ. "
                "Số lần đến mỗi điểm = Số vòng ở hộp Bản đồ."
            )
        else:
            self.motion_points_hint.setText(
                "Chưa có điểm trên bản đồ. Hãy đặt điểm ở tab Bản đồ && Điều hướng."
            )
        self._refresh_motion_test_status()

    def _start_motion_test(self, points: List[TestPoint], loop_count=None, infinite: bool = False) -> None:
        if self.motion_test_active:
            return
        if not points:
            QMessageBox.warning(
                self, "Chưa có điểm test",
                "Hãy đặt điểm trên bản đồ trước; tab này tự đồng bộ từ file điểm đến.",
            )
            return
        selected_map = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        localization_map = getattr(self, "localization_map", None)
        if (
            selected_map and localization_map
            and str(Path(selected_map).resolve()) != str(Path(localization_map).resolve())
        ):
            QMessageBox.warning(
                self, "Sai bản đồ",
                "Bản đồ đang chọn khác bản đồ AMCL đang nạp. "
                "Chọn đúng bản đồ hoặc bật lại AMCL trước khi kiểm thử.",
            )
            return
        if not self.nav2_action_ready or not self.ros.nav_client.server_is_ready():
            QMessageBox.warning(
                self, "Nav2 chưa sẵn sàng",
                "Action NavigateToPose chưa sẵn sàng. Kiểm tra Nav2 rồi thử lại.",
            )
            return
        if not self._has_fresh_map_pose():
            QMessageBox.warning(
                self, "Chưa có pose AMCL",
                "Dashboard chưa nhận pose map mới. Đặt 2D Pose Estimate và chờ AMCL ổn định.",
            )
            return
        if self.latest_stm_safety_stop:
            QMessageBox.warning(
                self, "Safety stop đang bật",
                "STOP an toàn đang bật do vật cản/gateway. Di chuyển robot ra vùng an toàn rồi thử lại.",
            )
            return
        total = sum(point.attempts for point in points)
        loop_note = (
            f"\nVòng lặp: lặp mãi qua {len(points)} điểm tới khi bấm Dừng." if infinite else
            f"\nVòng lặp: {loop_count} vòng × {len(points)} điểm — mỗi điểm đến đúng {loop_count} lần "
            "(goal lỗi được thử lại tại chính điểm đó, tối đa 2 lần)."
            if loop_count else
            "\nChế độ kiểm thử: dùng số lần thử riêng của từng điểm."
        )
        total_text = "liên tục" if infinite else str(total)
        if QMessageBox.question(
            self, "Xác nhận chạy vòng lặp" if loop_count else "Xác nhận chạy kiểm thử",
            f"Robot sẽ tự chạy {total_text} goal Nav2 trên bản đồ hiện tại.{loop_note}\n"
            "Tab Kiểm thử && Báo cáo tự ghi số liệu từng lần đến.\n\n"
            "Đảm bảo vùng chạy trống, người vận hành đứng cạnh nút DỪNG KHẨN.\n"
            "Tiếp tục?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        ) != QMessageBox.Yes:
            return
        if self.mode != "NAV":
            self.set_mode("NAV")
        self.motion_test_points = points
        self.motion_test_plan = build_attempt_plan(points)
        self.motion_test_plan_index = 0
        self.motion_test_results = []
        self.motion_test_current = None
        self.motion_retry_count = 0
        self.motion_retries_total = 0
        self.motion_test_safety_prev = self.latest_stm_safety_stop
        self.motion_test_active = True
        self.motion_loop_active = int(loop_count or 0)
        self.motion_loop_infinite = bool(infinite)
        self.stop_motion_test_button.setEnabled(True)
        self._set_loop_buttons(running=True)
        self._motion_sample_timer.start()
        self._refresh_motion_results()
        self._motion_start_next()

    def _motion_start_next(self) -> None:
        if not self.motion_test_active or self.motion_test_current is not None:
            return                       # đang có goal chạy ⇒ không gửi trùng
        if self.motion_test_plan_index >= len(self.motion_test_plan):
            self._motion_finish_test("Đã hoàn tất kế hoạch kiểm thử.")
            return
        if self.mode != "NAV":
            self._motion_finish_test("Đã dừng: chế độ không còn là NAV.")
            return
        planned = self.motion_test_plan[self.motion_test_plan_index]
        point = planned.point
        map_pose = self.latest_map_pose
        odom_pose = getattr(self.ros, "latest_odom_pose", None)
        if map_pose is None or not self._has_fresh_map_pose():
            self._motion_finish_test("Đã dừng: mất pose AMCL trước khi gửi goal.")
            return
        self.motion_test_current = {
            "planned": planned,
            "started_at": time.monotonic(),
            "start_map": tuple(map_pose),
            "start_odom": tuple(odom_pose) if odom_pose is not None else None,
            "recoveries": 0,
            "min_clearance": None,
        }
        self.statusBar().showMessage(
            f"Kiểm thử: {point.label} lần {planned.attempt_index}/{point.attempts} "
            f"— đang gửi goal…"
        )
        if not self.ros.navigate_to(
            point.x, point.y, point.theta, frame_id="map",
            label=f"Test {point.label} {planned.attempt_index}",
        ):
            self._motion_record_current(success=False, collision=False)
            self._motion_after_attempt()

    def _motion_sample_live(self) -> None:
        current = self.motion_test_current
        if not self.motion_test_active or current is None:
            return
        self.report_sample_nav_response(current)
        snapshots = self.ros.latest_fusion_scan()
        if snapshots:
            latest = snapshots[-1]
            try:
                value = min_scan_range(
                    latest.get("ranges", ()),
                    latest.get("range_min", 0.0),
                    latest.get("range_max", math.inf),
                )
            except (AttributeError, TypeError, ValueError):
                value = None
            if value is not None:
                old = current.get("min_clearance")
                current["min_clearance"] = value if old is None else min(old, value)
        safety_now = self.latest_stm_safety_stop
        if safety_now is not None:
            previous = self.motion_test_safety_prev
            self.motion_test_safety_prev = safety_now
            if safety_now and previous is False:
                clearance = current.get("min_clearance")
                obstacle_close = (
                    clearance is not None
                    and float(clearance) <= MOTION_COLLISION_CLEARANCE_M
                )
                self._motion_record_current(success=False, collision=obstacle_close)
                if obstacle_close:
                    message = (
                        "Đã dừng: safety stop có vật cản gần. "
                        "Đã ghi nhận va chạm/dừng an toàn."
                    )
                else:
                    message = (
                        "Đã dừng: safety stop nhưng LiDAR không xác nhận vật cản gần; "
                        "không ghi nhận là va chạm."
                    )
                self._motion_finish_test(message, cancel_nav=True)

    def _motion_record_current(self, success: bool, collision: bool = False) -> None:
        current = self.motion_test_current
        if current is None:
            return
        point = current["planned"].point
        final_map = self.latest_map_pose
        final_odom = getattr(self.ros, "latest_odom_pose", None)
        error = pose_error(
            (point.x, point.y, point.theta), final_map
        ) if final_map is not None else None
        drift = None
        start_map = current.get("start_map")
        start_odom = current.get("start_odom")
        if (
            start_map is not None and final_map is not None
            and start_odom is not None and final_odom is not None
        ):
            try:
                drift = odom_drift_m(start_map, final_map, start_odom, final_odom)
            except (TypeError, ValueError):
                drift = None
        latency = max(0.0, time.monotonic() - float(current["started_at"]))
        self.motion_test_results.append(TestResult(
            point_label=point.label,
            attempt_index=current["planned"].attempt_index,
            success=bool(success),
            collision=bool(collision),
            latency_s=latency,
            x_error_m=error.x_m if error else None,
            y_error_m=error.y_m if error else None,
            theta_error_deg=math.degrees(error.theta_rad) if error else None,
            endpoint_error_m=error.endpoint_m if error else None,
            odom_drift_m=drift,
            min_clearance_m=current.get("min_clearance"),
            recoveries=int(current.get("recoveries", 0)),
            response_s=current.get("response_s"),
        ))
        self.motion_test_current = None
        self.motion_test_plan_index += 1
        self._refresh_motion_results()

    def _motion_after_attempt(self) -> None:
        if not self.motion_test_active:
            return
        last = self.motion_test_results[-1] if self.motion_test_results else None
        if last is not None and not last.success:
            # Mỗi điểm phải được đến đúng N lần: goal lỗi ⇒ thử lại CHÍNH điểm đó (tối đa 2 lần), lỗi vẫn ghi vào bảng.
            if self.motion_retry_count >= MOTION_RETRY_SAME_POINT:
                self._motion_finish_test(
                    f"Đã dừng an toàn: không tới được {last.point_label} sau {MOTION_RETRY_SAME_POINT + 1} lần thử.")
                return
            self.motion_retry_count += 1
            self.motion_retries_total += 1
            self.motion_test_plan_index = max(0, self.motion_test_plan_index - 1)
            self._update_loop_status(f"thử lại {last.point_label} ({self.motion_retry_count}/{MOTION_RETRY_SAME_POINT})")
            QTimer.singleShot(1500, self._motion_start_next)
            return
        self.motion_retry_count = 0
        if self.motion_test_plan_index >= len(self.motion_test_plan):
            if self.motion_loop_infinite and self.motion_test_points:
                next_round = self.motion_test_plan[-1].attempt_index + 1 if self.motion_test_plan else 1
                self.motion_test_plan = tuple(self.motion_test_plan) + tuple(
                    PlannedAttempt(point, next_round) for point in self.motion_test_points)
            else:
                self._motion_finish_test("Đã hoàn tất kế hoạch kiểm thử.")
                return
        self._update_loop_status()
        QTimer.singleShot(500, self._motion_start_next)

    def _set_loop_buttons(self, running: bool) -> None:
        if hasattr(self, "start_delivery_loop_button"):
            self.start_delivery_loop_button.setEnabled(not running)
            self.stop_delivery_loop_button.setEnabled(running)

    def _loop_visit_counts(self) -> Dict[str, int]:
        counts = {p.label: 0 for p in (self.motion_test_points or ())}
        for r in self.motion_test_results:
            if r.success:
                counts[r.point_label] = counts.get(r.point_label, 0) + 1
        return counts

    def _loop_visit_text(self) -> str:
        counts = self._loop_visit_counts()
        if not counts:
            return ""
        total = "∞" if self.motion_loop_infinite else str(self.motion_loop_active or "")
        return "· đã đến: " + ", ".join(f"{k} {v}/{total}" if total else f"{k} {v}" for k, v in counts.items())

    def _update_loop_status(self, extra: str = "") -> None:
        if not self.motion_test_active or not self.motion_test_plan:
            return
        idx = min(self.motion_test_plan_index, len(self.motion_test_plan) - 1)
        planned = self.motion_test_plan[idx]
        total = "∞" if self.motion_loop_infinite else str(self.motion_loop_active or planned.point.attempts)
        n = len(self.motion_test_points or ()) or 1
        pos = idx % n + 1
        text = (f"Vòng {planned.attempt_index}/{total} · tới {planned.point.label} ({pos}/{n})"
                + (f" · {extra}" if extra else "") + f" {self._loop_visit_text()}")
        if hasattr(self, "delivery_loop_status"):
            self.delivery_loop_status.setText(text)
        if hasattr(self, "motion_run_hint"):
            self.motion_run_hint.setText(f"Đang ghi: {text}")

    def _motion_on_nav_finished(self, result: int) -> None:
        if not self.motion_test_active or self.motion_test_current is None:
            return
        self._motion_record_current(success=int(result) == 4, collision=False)
        self._motion_after_attempt()

    def _motion_on_nav_error(self, detail: str = "") -> None:
        if not self.motion_test_active or self.motion_test_current is None:
            return
        self._motion_record_current(success=False, collision=False)
        self._motion_after_attempt()

    def _motion_finish_test(self, message: str, cancel_nav: bool = False) -> None:
        was_active = self.motion_test_active
        self.motion_test_active = False
        self._motion_sample_timer.stop()
        self.motion_test_current = None
        self.stop_motion_test_button.setEnabled(False)
        self._set_loop_buttons(running=False)
        loop_active = int(getattr(self, "motion_loop_active", 0) or 0)
        self.motion_loop_active = 0
        self.motion_loop_infinite = False
        if loop_active and message.startswith("Đã hoàn tất"):
            arrived = sum(1 for r in self.motion_test_results if r.success)
            message = (f"Hoàn tất: mỗi điểm đến đúng {loop_active} lần ({arrived} lần đến, "
                       f"{self.motion_retries_total} lần thử lại).")
        if hasattr(self, "delivery_loop_status"):
            self.delivery_loop_status.setText(f"Vòng lặp: {message} {self._loop_visit_text()}".strip())
        if hasattr(self, "motion_run_hint"):
            self.motion_run_hint.setText("Chạy: ▶ Chạy vòng lặp ở tab Điều khiển (tự ghi số liệu)")
        if cancel_nav:
            self.ros.cancel_navigation()
        self._refresh_motion_results()
        self._refresh_motion_test_status()
        if was_active:
            self.statusBar().showMessage(message, 8000)

    def stop_motion_test(self, message: str = "Đã dừng kiểm thử.") -> None:
        if not self.motion_test_active:
            return
        self._motion_finish_test(message, cancel_nav=True)

    def _refresh_motion_results(self) -> None:
        if not hasattr(self, "motion_attempts_value"):
            return
        self.refresh_report()
        rows = self.motion_test_results
        summary = summarize_results(rows, self.motion_test_points)
        self.motion_attempts_value.setText(str(summary.attempts))
        self.motion_completed_value.setText(str(summary.completed))
        self.motion_collisions_value.setText(str(summary.collisions))
        self.motion_rate_value.setText(f"{summary.completion_rate:.1%}")
        self._motion_value(self.motion_clearance_value, summary.min_clearance_m, " m", 2)
        if summary.latency_mean_s is None:
            self.motion_latency_value.setText("--")
        else:
            self.motion_latency_value.setText(
                f"{summary.latency_mean_s:.1f} / {summary.latency_max_s:.1f} s"
            )
        self.motion_recoveries_value.setText(str(summary.recoveries))
        self.motion_failed_value.setText(str(summary.attempts - summary.completed))
        if summary.odom_drift.count:
            self.motion_odom_label.setText(
                f"Odom drift: mean {summary.odom_drift.mean:.3f} m · "
                f"max {summary.odom_drift.max_abs:.3f} m · "
                f"std {summary.odom_drift.std:.3f} m"
            )
        else:
            self.motion_odom_label.setText("Odom drift: --")

        error_rows = (
            ("Trục X (m)", summary.x, ""),
            ("Trục Y (m)", summary.y, ""),
            ("Theta (°)", summary.theta, ""),
            ("Điểm cuối (m)", summary.endpoint, ""),
        )
        for row, (label, stats, _suffix) in enumerate(error_rows):
            values = (
                f"{stats.mean:.3f}" if stats.count else "--",
                f"{stats.max_abs:.3f}" if stats.count else "--",
                f"{stats.std:.3f}" if stats.count else "--",
                f"{stats.mean_abs:.3f}" if stats.count else "--",
            )
            self.motion_error_table.setItem(row, 0, QTableWidgetItem(label))
            for column, text in enumerate(values, start=1):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                self.motion_error_table.setItem(row, column, item)

        self.motion_point_results.setRowCount(0)
        for point_summary in summary.per_point:
            row = self.motion_point_results.rowCount()
            self.motion_point_results.insertRow(row)
            values = (
                point_summary.label,
                str(point_summary.attempts),
                str(point_summary.completed),
                str(point_summary.collisions),
                f"{point_summary.completion_rate:.1%}",
                f"{point_summary.endpoint_mean_m:.3f}" if point_summary.endpoint_mean_m is not None else "--",
                f"{point_summary.endpoint_max_m:.3f}" if point_summary.endpoint_max_m is not None else "--",
            )
            for column, text in enumerate(values):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                self.motion_point_results.setItem(row, column, item)

        self.motion_detail_table.setRowCount(0)
        for index, result in enumerate(rows, start=1):
            row = self.motion_detail_table.rowCount()
            self.motion_detail_table.insertRow(row)
            values = (
                str(index),
                result.point_label,
                "Đạt" if result.success else ("Va chạm" if result.collision else "Lỗi"),
                f"{result.x_error_m:.3f}" if result.x_error_m is not None else "--",
                f"{result.y_error_m:.3f}" if result.y_error_m is not None else "--",
                f"{result.theta_error_deg:.2f}" if result.theta_error_deg is not None else "--",
                f"{result.endpoint_error_m:.3f}" if result.endpoint_error_m is not None else "--",
                f"{result.odom_drift_m:.3f}" if result.odom_drift_m is not None else "--",
                f"{result.min_clearance_m:.2f}" if result.min_clearance_m is not None else "--",
                f"{result.latency_s:.2f}" if result.latency_s is not None else "--",
                str(result.recoveries),
                "Có" if result.collision else "Không",
            )
            for column, text in enumerate(values):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                self.motion_detail_table.setItem(row, column, item)
        self.refresh_motion_chart()

    def refresh_motion_chart(self, *_args) -> None:
        if not hasattr(self, "motion_chart"):
            return
        mode = self.motion_chart_combo.currentData() if hasattr(self, "motion_chart_combo") else "attempts"
        rows = self.motion_test_results
        summary = summarize_results(rows, self.motion_test_points)
        if mode == "attempts":
            labels = [item.label for item in summary.per_point]
            series = [
                ("Thử", [item.attempts for item in summary.per_point], MotionChart.COLORS[0]),
                ("Đạt", [item.completed for item in summary.per_point], MotionChart.COLORS[1]),
                ("Va chạm", [item.collisions for item in summary.per_point], MotionChart.COLORS[2]),
            ]
            self.motion_chart.set_data("Số lần theo điểm", labels, series, line=False)
        elif mode == "endpoint":
            labels = [item.label for item in summary.per_point]
            series = [
                ("TB lỗi cuối", [item.endpoint_mean_m or 0.0 for item in summary.per_point],
                 MotionChart.COLORS[0]),
                ("Max lỗi cuối", [item.endpoint_max_m or 0.0 for item in summary.per_point],
                 MotionChart.COLORS[2]),
            ]
            self.motion_chart.set_data("Sai số điểm cuối (m)", labels, series, line=False)
        elif mode == "latency":
            labels = [f"Lần {index + 1}" for index in range(len(rows))]
            values = [row.latency_s or 0.0 for row in rows]
            self.motion_chart.set_data("Latency theo lần chạy (s)", labels,
                                       [("Latency", values, MotionChart.COLORS[0])], line=True)
        else:
            labels = [f"Lần {index + 1}" for index in range(len(rows))]
            values = [row.min_clearance_m or 0.0 for row in rows]
            self.motion_chart.set_data("Min LiDAR theo lần chạy (m)", labels,
                                       [("Min LiDAR", values, MotionChart.COLORS[3])], line=True)

    def showEvent(self, event):  # noqa: N802 (Qt API)
        super().showEvent(event)
        if not getattr(self, "_overview_sized", False) and hasattr(self, "overview_splitter"):
            self._overview_sized = True
            QTimer.singleShot(0, lambda: self.overview_splitter.setSizes(
                [int(self.overview_splitter.width() * 0.6), int(self.overview_splitter.width() * 0.4)]))

    def build_header(self) -> QWidget:
        """Thanh trạng thái HMI gọn cho nửa màn hình: nhận dạng | 4 trạng thái (2×2) | 4 chế độ (2×2) |
        DỪNG KHẨN (luôn hiện, ngoài cùng bên phải)."""
        bar = QFrame()
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(10)
        ident = QVBoxLayout()
        ident.setSpacing(0)
        title = QLabel("MECANUM AMR")
        subtitle = QLabel("ROS 2 · Bảng điều khiển")
        ui_theme.style_top_bar(bar, title, subtitle)
        ident.addWidget(title)
        ident.addWidget(subtitle)
        ident.addStretch()
        layout.addLayout(ident)
        status_grid = QGridLayout()
        status_grid.setSpacing(4)
        self.esp_status = QLabel("ESP32: OFFLINE")
        self.stm_status = QLabel("STM32: OFFLINE")
        self.core_status = QLabel("LÕI ROBOT: OFFLINE")
        self.mode_status = QLabel("MODE: STOP")
        for index, label in enumerate((self.esp_status, self.stm_status, self.core_status, self.mode_status)):
            label.setAlignment(Qt.AlignCenter)
            label.setMinimumWidth(128)
            label.setStyleSheet(ui_theme.status_qss("idle", "5px 8px"))
            status_grid.addWidget(label, index // 2, index % 2)
        layout.addLayout(status_grid, 3)
        mode_grid = QGridLayout()
        mode_grid.setSpacing(4)
        self.mode_buttons = {}
        for index, (text, mode, role) in enumerate((
            ("ĐIỀU KHIỂN", "MANUAL", "primary"),
            ("MIT", "MIT", "mode"),
            ("TỰ HÀNH", "AUTO", "success"),
            ("NAV2", "NAV", "warning"),
            ("AI", "NL", "mode"),
        )):
            button = QPushButton(text)
            button.setMinimumHeight(30)
            button.setToolTip({"MANUAL": "Điều khiển tay (bàn phím / tay cầm)",
                               "MIT": "Điều khiển từ app MIT App Inventor",
                               "AUTO": "Tự hành tránh vật cản",
                               "NAV": "Điều hướng Nav2 tới đích",
                               "NL": "Trợ lý AI (bonsai-2): nói chuyện bằng tiếng Việt, AI gợi ý và nhờ controller "
                                     "di chuyển an toàn. Tắt: nút DỪNG KHẨN."}[mode])
            set_role(button, "secondary")          # ADR-043: nút chế độ trung tính; chế độ đang chạy tô màu nhấn
            self.mode_buttons[mode] = button
            button.clicked.connect(lambda _checked=False, value=mode: self.request_control_mode(value))
            mode_grid.addWidget(button, index // 2, index % 2)
        layout.addLayout(mode_grid, 2)
        estop = QPushButton("DỪNG\nKHẨN")
        estop.setMinimumWidth(118)
        estop.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Expanding)
        estop.setToolTip("Dừng khẩn cấp: chuyển chế độ STOP ngay lập tức")
        set_role(estop, "estop")
        estop.clicked.connect(lambda _checked=False: self.request_control_mode("STOP"))
        layout.addWidget(estop)
        self._highlight_mode("STOP")
        return bar

    def build_overview(self) -> QWidget:
        page = QWidget()
        page_layout = QHBoxLayout(page)
        page_layout.setContentsMargins(4, 4, 4, 4)
        # Bố cục HMI: [vùng quan sát: camera | bản đồ Nav2 (tự xếp dọc khi hẹp)] | [cột điều khiển].
        outer = QSplitter(Qt.Horizontal)
        outer.setChildrenCollapsible(False)
        outer.setHandleWidth(6)
        page_layout.addWidget(outer)
        layout = ResponsiveSplitter(Qt.Horizontal)
        layout.setChildrenCollapsible(False)
        layout.setHandleWidth(6)
        outer.addWidget(layout)

        left_stack_widget = QWidget()
        left_stack = QVBoxLayout(left_stack_widget)
        left_stack.setContentsMargins(0, 0, 0, 0)
        camera_box = QGroupBox("Camera realtime — HTTP trực tiếp qua Wi‑Fi (không DDS)")
        camera_layout = QVBoxLayout(camera_box)
        # ADR-021: vẽ bằng paintEvent — đặt ảnh mới không relayout cả cửa sổ như QLabel.setPixmap.
        self.camera_label = CameraView("Đang kết nối camera…")
        camera_layout.addWidget(self.camera_label, 1)
        self.camera_status_label = QLabel("Camera tự mở khi app khởi động; ảnh đi Wi‑Fi trực tiếp.")
        hint(self.camera_status_label)
        camera_layout.addWidget(self.camera_status_label)
        fusion_controls = QHBoxLayout()
        self.fusion_checkbox = QCheckBox("Hiển thị điểm LiDAR lên ảnh")
        self.fusion_checkbox.setChecked(False)
        self.fusion_checkbox.toggled.connect(self._on_fusion_toggled)
        fusion_controls.addWidget(self.fusion_checkbox)
        self.fusion_status_label = QLabel("FUSION_OFF")
        # Một dòng, chiều cao cố định, không giãn theo chữ: chữ đổi 5 lần/s + xuống dòng từng làm khung camera co giãn (nhấp nháy).
        self.fusion_status_label.setWordWrap(False)
        self.fusion_status_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        hint(self.fusion_status_label)
        self.fusion_status_label.setFixedHeight(self.fusion_status_label.sizeHint().height())
        fusion_controls.addWidget(self.fusion_status_label, 1)
        camera_layout.addLayout(fusion_controls)
        camera_url_row = QHBoxLayout()
        self.camera_url_edit = QLineEdit(
            default_camera_stream_url()
        )
        self.camera_url_edit.setPlaceholderText("http://<IP Raspberry>:8080/stream")
        self.camera_url_edit.setToolTip(
            "Camera tự kết nối khi mở app. Sửa URL rồi nhấn Enter để kết nối lại."
        )
        self.camera_url_edit.returnPressed.connect(self.connect_camera_stream)
        camera_url_row.addWidget(self.camera_url_edit, 1)
        camera_layout.addLayout(camera_url_row)
        camera_controls = QHBoxLayout()
        # The 3D robot window is optional: app.py starts with the dashboard
        # and the 2D map window only, and this button opens/closes it.
        self.rviz_3d_button = QPushButton("Cửa sổ 3D: Mở")
        self.rviz_3d_button.clicked.connect(self.toggle_rviz_3d)
        camera_controls.addWidget(self.rviz_3d_button)
        self.camera_recheck_button = QPushButton("Kiểm tra lại camera")
        self.camera_recheck_button.setToolTip(
            "Kiểm tra gateway WSL:8080 (portproxy camera) không block Qt."
        )
        self.camera_recheck_button.clicked.connect(self.recheck_camera_health)
        camera_controls.addWidget(self.camera_recheck_button)
        camera_controls.addStretch()
        camera_layout.addLayout(camera_controls)
        left_stack.addWidget(camera_box, 1)

        layout.addWidget(left_stack_widget)

        map_box = QGroupBox("Bản đồ")
        map_layout = QVBoxLayout(map_box)
        # Chọn bản đồ ngay tại đây (dùng chung danh sách với mục Nav2) ⇒ bản đồ hiện để đặt/lưu điểm TRƯỚC khi bật Nav2.
        overview_select_row = QHBoxLayout()
        overview_select_row.addWidget(QLabel("Chọn bản đồ:"))
        self.overview_map_combo = QComboBox()
        self.overview_map_combo.setToolTip("Cùng danh sách và cùng lựa chọn với mục Nav2 ở tab Bản đồ & Điều hướng.")
        overview_select_row.addWidget(self.overview_map_combo, 1)
        overview_refresh = QPushButton("Tải lại")
        overview_refresh.clicked.connect(lambda: self.refresh_saved_maps())
        overview_select_row.addWidget(overview_refresh)
        self.costmap_view_button = QPushButton("Xem costmap")
        self.costmap_view_button.setCheckable(True)
        self.costmap_view_button.setChecked(True)
        self.costmap_view_button.setToolTip(
            "Hiện dải chi phí quanh vật cản để không đặt điểm vào đó. Nav2 chưa chạy ⇒ costmap xem trước từ bản đồ + thông số "
            "costmap đã lưu (cùng thông số Nav2 sẽ dùng); Nav2 đang chạy ⇒ costmap thật.")
        self.costmap_view_button.toggled.connect(lambda _on: self._refresh_normalized_map_visibility())
        overview_select_row.addWidget(self.costmap_view_button)
        map_layout.addLayout(overview_select_row)
        self.route_map_view = RouteMapView()
        self.route_map_view.hide()
        map_layout.addWidget(self.route_map_view, 1)
        # ADR-031: công cụ như RViz ngay trên bản đồ — nhấn = vị trí, kéo = hướng, thả = thực hiện. Mọi goal đi qua
        # dashboard (một chủ) nên dùng song song với RViz không xung đột.
        tools = QHBoxLayout()
        self.map_tool_buttons = {}
        for key, text, tip in (
            ("initial", "⊕ 2D Pose Estimate", "Đặt vị trí ban đầu cho AMCL (như RViz): nhấn vào chỗ robot đứng, kéo theo hướng mũi robot."),
            ("goal2d", "➤ 2D Goal Pose", "Gửi đích nhanh cho Nav2: nhấn vào đích, kéo để chọn hướng, thả để đi."),
            ("nav2", "⚑ Nav2 Goal", "Gửi đích Nav2 và theo dõi tiến trình (quãng còn lại, thời gian, số lần hồi phục)."),
            ("mark", "✎ Đánh dấu điểm", "Đánh dấu một vị trí (nhấn + kéo hướng) rồi đặt tên tự do để lưu thành điểm đến."),
        ):
            button = QPushButton(text)
            button.setCheckable(True)
            button.setToolTip(tip)
            button.toggled.connect(lambda on, k=key: self.select_map_tool(k, on))
            tools.addWidget(button)
            self.map_tool_buttons[key] = button
        tools.addStretch()
        map_layout.addLayout(tools)
        self.nav_progress_label = QLabel("Nav2: chưa có đích")
        self.nav_progress_label.setStyleSheet(f"color:{ui_theme.MUTED}; font-size:11px")
        map_layout.addWidget(self.nav_progress_label)
        self.normalized_map_status = QLabel(
            "Chờ AMCL nạp bản đồ"
        )
        self.normalized_map_status.setStyleSheet(f"color:{ui_theme.MUTED}; font-size:10px")
        map_layout.addWidget(self.normalized_map_status)
        cost_legend = QLabel(
            "Cost 0  "
            "<span style='color:#5600a8'>■</span>"
            "<span style='color:#0040ff'>■</span>"
            "<span style='color:#00dcff'>■</span>"
            "<span style='color:#00dc96'>■</span>"
            "<span style='color:#28d228'>■</span>"
            "<span style='color:#ffe600'>■</span>"
            "<span style='color:#ff7d00'>■</span>"
            "<span style='color:#ff1919'>■</span>"
            " Cost 255 (cao/nguy hiểm)"
        )
        cost_legend.setTextFormat(Qt.RichText)
        cost_legend.setStyleSheet("font-size:10px")
        map_layout.addWidget(cost_legend)
        destination_row = QHBoxLayout()
        destination_row.addWidget(QLabel("Nhãn"))
        self.overview_destination_name = QLineEdit()
        self.overview_destination_name.setPlaceholderText("Tên tự do: Bàn làm việc, Cửa phòng, Trạm sạc…")
        self.overview_destination_name.setToolTip(
            "Đặt tên tùy ý. Điểm này tự xuất hiện trong tab Kiểm thử & Báo cáo."
        )
        destination_row.addWidget(self.overview_destination_name, 2)
        self.overview_goal_x = self.make_float(-50.0, 50.0, 0.0, 2, " m")
        self.overview_goal_y = self.make_float(-50.0, 50.0, 0.0, 2, " m")
        self.overview_goal_theta = self.make_float(-3.15, 3.15, 0.0, 2, " rad")
        for label, field in (("X", self.overview_goal_x), ("Y", self.overview_goal_y),
                             ("θ", self.overview_goal_theta)):
            destination_row.addWidget(QLabel(label))
            destination_row.addWidget(field)
        map_layout.addLayout(destination_row)
        destination_actions = QHBoxLayout()
        self.pick_destination_button = QPushButton("Chọn điểm trên map")
        self.pick_destination_button.clicked.connect(self.toggle_map_goal_pick)
        self.save_destination_button = QPushButton("Lưu điểm đến")
        self.save_destination_button.clicked.connect(self.save_overview_destination)
        self.overview_destinations_combo = QComboBox()
        self.overview_destinations_combo.addItem("-- Điểm đến đã lưu --", None)
        self.overview_destinations_combo.currentIndexChanged.connect(self.select_overview_destination)
        self.go_to_destination_button = QPushButton("ĐI TỚI ĐIỂM")
        set_role(self.go_to_destination_button, "primary")
        self.go_to_destination_button.clicked.connect(self.send_overview_destination)
        destination_actions.addWidget(self.pick_destination_button)
        destination_actions.addWidget(self.save_destination_button)
        destination_actions.addWidget(self.overview_destinations_combo, 1)
        destination_actions.addWidget(self.go_to_destination_button)
        map_layout.addLayout(destination_actions)
        mark_actions = QHBoxLayout()
        clear_goal_mark = QPushButton("Xóa dấu đích trên map")
        clear_goal_mark.clicked.connect(self.clear_overview_goal_mark)
        delete_destination = QPushButton("Xóa điểm đến đã lưu")
        delete_destination.clicked.connect(self.delete_overview_destination)
        clear_route_marks = QPushButton("Xóa dấu tuyến")
        clear_route_marks.clicked.connect(self.clear_overview_route_marks)
        # ADR-150: xoá hết điểm đến của map để gán lại nơi đến (có .bak).
        self.delete_all_destinations_button = QPushButton("Xóa tất cả điểm đến")
        self.delete_all_destinations_button.setToolTip(
            "Xóa toàn bộ điểm đến đã gán trên map này (bản cũ lưu ở map_destinations.json.bak).")
        self.delete_all_destinations_button.clicked.connect(self.delete_all_overview_destinations)
        mark_actions.addWidget(clear_goal_mark)
        mark_actions.addWidget(delete_destination)
        mark_actions.addWidget(self.delete_all_destinations_button)
        mark_actions.addWidget(clear_route_marks)
        mark_actions.addStretch()
        map_layout.addLayout(mark_actions)
        # Vòng lặp qua các điểm đã lưu (bật lại theo yêu cầu người dùng 2026-12-06; logic start/stop_delivery_loop sẵn có).
        loop_row = QHBoxLayout()
        loop_row.addWidget(QLabel("Vòng lặp"))
        self.delivery_loop_count = QSpinBox()
        self.delivery_loop_count.setRange(0, 999)
        self.delivery_loop_count.setValue(0)
        self.delivery_loop_count.setSpecialValueText("∞")
        self.delivery_loop_count.setSuffix(" vòng")
        self.delivery_loop_count.setToolTip("Số vòng đi qua tất cả điểm đã lưu; 0 = lặp mãi tới khi bấm Dừng.")
        loop_row.addWidget(self.delivery_loop_count)
        self.start_delivery_loop_button = QPushButton("▶ Chạy vòng lặp")
        set_role(self.start_delivery_loop_button, "primary")
        self.start_delivery_loop_button.setToolTip(
            "Bật Nav2 trước. Robot đi liên tục lần lượt qua các điểm đến đã lưu (theo thứ tự lưu) rồi lặp lại.")
        self.start_delivery_loop_button.clicked.connect(self.start_delivery_loop)
        self.stop_delivery_loop_button = QPushButton("■ Dừng")
        self.stop_delivery_loop_button.setEnabled(False)
        self.stop_delivery_loop_button.clicked.connect(self.stop_delivery_loop)
        loop_row.addWidget(self.start_delivery_loop_button, 2)
        loop_row.addWidget(self.stop_delivery_loop_button, 1)
        map_layout.addLayout(loop_row)
        self.delivery_loop_status = QLabel("Vòng lặp: chưa chạy — bật Nav2, lưu ≥ 1 điểm đến rồi bấm Chạy.")
        self.delivery_loop_status.setStyleSheet(f"color:{ui_theme.MUTED}; font-size:11px")
        map_layout.addWidget(self.delivery_loop_status)
        self.route_map_view.destination_selected.connect(self.set_overview_goal_from_map)
        self.route_map_view.pose_tool_finished.connect(self.on_map_pose_tool)
        layout.addWidget(map_box)

        right_widget = QWidget()
        right = QVBoxLayout(right_widget)
        right.addWidget(self.build_motion_pad())
        right.addWidget(self.build_inverse_kinematics_panel())
        sensor_box = QGroupBox("Khoảng cách siêu âm")
        sensor_layout = QGridLayout(sensor_box)
        self.sensor_labels = []
        # sensor_cm luôn theo thứ tự logic FRONT, LEFT, RIGHT, REAR. Giữ cách
        # ghi góc đúng theo ký hiệu trên bố trí cảm biến thực tế của robot.
        for index, name in enumerate(("Trước 90°", "Phải 45°", "Trái 135°", "Sau")):
            sensor_layout.addWidget(QLabel(name), index, 0)
            value = QLabel("-- cm")
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setStyleSheet("font-size:20px; font-weight:600")
            self.sensor_labels.append(value)
            sensor_layout.addWidget(value, index, 1)
        self.auto_reason = QLabel("AUTO: --")
        self.auto_reason.setWordWrap(True)
        sensor_layout.addWidget(self.auto_reason, 4, 0, 1, 2)
        right.addWidget(sensor_box)
        right.addWidget(self.build_imu_panel())
        right.addStretch()
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setFrameShape(QScrollArea.NoFrame)
        right_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        right_scroll.setMinimumWidth(380)
        right_scroll.setWidget(right_widget)
        outer.addWidget(right_scroll)
        outer.setStretchFactor(0, 3)
        outer.setStretchFactor(1, 2)
        self.overview_splitter = outer
        return page

    def build_imu_panel(self) -> QWidget:
        box = QGroupBox("MPU6050 GY-521 — IMU realtime")
        layout = QGridLayout(box)
        self.imu_status = QLabel("OFFLINE")
        self.imu_status.setAlignment(Qt.AlignCenter)
        self.imu_status.setStyleSheet(
            ui_theme.status_qss("idle", "5px")
        )
        self.imu_rate = QLabel("-- Hz")
        self.imu_rate.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        layout.addWidget(QLabel("Trạng thái"), 0, 0)
        layout.addWidget(self.imu_status, 0, 1)
        layout.addWidget(QLabel("Tần số"), 1, 0)
        layout.addWidget(self.imu_rate, 1, 1)

        self.imu_accel = QLabel("X trước --   Y trái --   Z lên -- m/s²")
        self.imu_gyro = QLabel("X trước --   Y trái --   Z lên -- °/s")
        self.imu_tilt = QLabel("Roll --°   Pitch --°")
        self.imu_temperature = QLabel("-- °C")
        for label in (self.imu_accel, self.imu_gyro, self.imu_tilt):
            label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            label.setStyleSheet("font-family:monospace; font-weight:600")
        self.imu_temperature.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        layout.addWidget(QLabel("Gia tốc"), 2, 0)
        layout.addWidget(self.imu_accel, 2, 1)
        layout.addWidget(QLabel("Gyroscope"), 3, 0)
        layout.addWidget(self.imu_gyro, 3, 1)
        layout.addWidget(QLabel("Độ nghiêng"), 4, 0)
        layout.addWidget(self.imu_tilt, 4, 1)
        layout.addWidget(QLabel("Nhiệt độ chip"), 5, 0)
        layout.addWidget(self.imu_temperature, 5, 1)
        self.motion_status = QLabel("ĐỨNG YÊN")
        self.motion_status.setAlignment(Qt.AlignCenter)
        self.motion_status.setStyleSheet(
            ui_theme.status_qss("idle", "5px")
        )
        layout.addWidget(QLabel("Chuyển động thực"), 6, 0)
        layout.addWidget(self.motion_status, 6, 1)
        self.motion_guard = QCheckBox("Chặn odometry khi bánh quay nhưng thân xe đứng yên")
        self.motion_guard.setToolTip(
            "So sánh encoder với IMU đã lọc Madgwick: khi bánh quay nhưng thân xe "
            "thực sự đứng yên (kê xe/trượt) liên tục 0,6 giây, vận tốc gửi cho EKF "
            "bị chặn để robot không 'chạy ma' trên bản đồ. Áp dụng cả MANUAL và Nav2; "
            "đây là kiểm tra dựa trên chuyển động IMU, không phải định vị tuyệt đối."
        )
        self.motion_guard.setChecked(True)
        self.motion_guard.toggled.connect(self.set_motion_guard)
        layout.addWidget(self.motion_guard, 7, 0, 1, 2)
        note = QLabel(
            "Trục chuẩn: X tiến, Y trái, Z lên. Roll/Pitch tính từ trọng lực; "
            "yaw dùng gyro + encoder. EKF hợp nhất IMU (Madgwick) + encoder."
        )
        note.setWordWrap(True)
        hint(note)
        layout.addWidget(note, 8, 0, 1, 2)
        return box

    def build_motion_pad(self) -> QWidget:
        # The on-screen direction buttons (9-way D-pad + 2 rotate buttons) are
        # hidden for a cleaner UI.  Movement is still driven by the arrow keys
        # / gamepad, which set active_motion and call repeat_motion() directly;
        # start_move() and start_rotation() are kept as the control-logic entry
        # points so the driving logic itself is unchanged.  Only the PWM speed
        # controls remain in this panel.
        box = QGroupBox("PWM Mecanum (điều khiển: phím mũi tên / gamepad)")
        layout = QVBoxLayout(box)

        speed_header = QHBoxLayout()
        speed_header.addWidget(QLabel("PWM vận hành:"))
        self.pwm_value = QLabel()
        self.pwm_value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        speed_header.addWidget(self.pwm_value, 1)
        layout.addLayout(speed_header)
        self.pwm_slider = QSlider(Qt.Horizontal)
        self.pwm_slider.setRange(MANUAL_PWM_MIN, PWM_MANUAL_MAX)
        self.pwm_slider.setValue(PWM_MANUAL_DEFAULT)
        self.pwm_slider.setSingleStep(5)
        self.pwm_slider.setPageStep(10)
        self.pwm_slider.setMinimumWidth(220)
        self.pwm_slider.valueChanged.connect(self.update_manual_pwm_label)
        self.ros.set_manual_pwm_limit(self.pwm_slider.value())
        layout.addWidget(self.pwm_slider)
        pwm_note = QLabel(
            "Một thanh PWM 100–200 cho mọi điều khiển tự do: tay cầm/phím (tự do, SLAM, AMCL), Trợ lý AI, tự hành AUTO và "
            "MIT app. PWM 100 ≈ 30 rpm, 200 ≈ 60 rpm. Nav2 có thanh PWM riêng ở tab Bản đồ & Điều hướng."
        )
        pwm_note.setWordWrap(True)
        hint(pwm_note)
        layout.addWidget(pwm_note)

        # ADR-039: AUTO dùng chung thanh PWM tự do ⇒ ẩn thanh AUTO riêng (vẫn giữ widget để đồng bộ với tab PID).
        auto_header = QHBoxLayout()
        auto_title = QLabel("PWM tự hành (AUTO):")
        auto_title.setVisible(False)
        auto_header.addWidget(auto_title)
        self.auto_pwm_main_label = QLabel(str(PWM_AUTO_DEFAULT))
        self.auto_pwm_main_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        auto_header.addWidget(self.auto_pwm_main_label, 1)
        layout.addLayout(auto_header)
        self.auto_pwm_main = QSlider(Qt.Horizontal)
        self.auto_pwm_main.setRange(PWM_OPERATIONAL_MIN, PWM_OPERATIONAL_MAX)
        self.auto_pwm_main.setValue(PWM_AUTO_DEFAULT)
        self.auto_pwm_main.setSingleStep(5)
        self.auto_pwm_main.setPageStep(10)
        self.auto_pwm_main.setMinimumWidth(220)
        self.auto_pwm_main.valueChanged.connect(self.on_auto_pwm_main_changed)
        layout.addWidget(self.auto_pwm_main)
        self.auto_pwm_main.setVisible(False)
        self.auto_pwm_main_label.setVisible(False)
        return box

    def build_inverse_kinematics_panel(self) -> QWidget:
        box = QGroupBox("Động học nghịch Mecanum — nhập vận tốc thân xe")
        layout = QGridLayout(box)
        # Keep the requested body twist range wide enough for calibration and
        # IK experiments.  body_to_wheel_rpm() and the controller scale the
        # four wheel targets together to the configured motor RPM limit, so a
        # larger entry cannot bypass the drivetrain speed cap.
        self.ik_vx = self.make_float(-2.00, 2.00, 0.0, 3, " m/s")
        self.ik_vy = self.make_float(-2.00, 2.00, 0.0, 3, " m/s")
        self.ik_wz = self.make_float(-6.00, 6.00, 0.0, 3, " rad/s")
        self.ik_vx.setSingleStep(0.01)
        self.ik_vy.setSingleStep(0.01)
        self.ik_wz.setSingleStep(0.05)
        layout.addWidget(QLabel("vx — tiến (+) / lùi (−)"), 0, 0)
        layout.addWidget(self.ik_vx, 0, 1)
        layout.addWidget(QLabel("vy — trái (+) / phải (−)"), 1, 0)
        layout.addWidget(self.ik_vy, 1, 1)
        layout.addWidget(QLabel("wz — quay trái (+) / phải (−)"), 2, 0)
        layout.addWidget(self.ik_wz, 2, 1)
        for field in (self.ik_vx, self.ik_vy, self.ik_wz):
            field.valueChanged.connect(self.update_inverse_kinematics_preview)

        self.ik_duration = self.make_float(0.1, 60.0, 2.0, 1, " giây")
        self.ik_duration.setSingleStep(0.5)
        layout.addWidget(QLabel("Thời gian chạy tự động"), 3, 0)
        layout.addWidget(self.ik_duration, 3, 1)

        self.ik_wheel_rpm = QLabel("FL 0.0 | FR 0.0 | RL 0.0 | RR 0.0 RPM")
        self.ik_wheel_rpm.setAlignment(Qt.AlignCenter)
        self.ik_wheel_rpm.setWordWrap(True)
        self.ik_wheel_rpm.setStyleSheet(
            f"font-family:monospace; font-weight:600; padding:6px; background:#f1f4f7; color:{ui_theme.TEXT}; "
            f"border:1px solid {ui_theme.BORDER}; border-radius:6px"
        )
        layout.addWidget(self.ik_wheel_rpm, 4, 0, 1, 2)
        self.ik_dynamic_model = QLabel()
        self.ik_dynamic_model.setAlignment(Qt.AlignCenter)
        self.ik_dynamic_model.setWordWrap(True)
        layout.addWidget(self.ik_dynamic_model, 5, 0, 1, 2)

        run_button = QPushButton("Giữ để chạy động học nghịch")
        set_role(run_button, "primary")
        run_button.pressed.connect(self.start_inverse_kinematics)
        run_button.released.connect(self.stop_motion)
        stop_button = QPushButton("DỪNG IK")
        set_role(stop_button, "danger")
        stop_button.clicked.connect(self.stop_motion)
        auto_button = QPushButton("CHẠY TỰ ĐỘNG (không cần giữ)")
        set_role(auto_button, "success")
        auto_button.clicked.connect(self.start_inverse_kinematics_timed)
        layout.addWidget(run_button, 6, 0)
        layout.addWidget(auto_button, 6, 1)
        layout.addWidget(stop_button, 7, 0, 1, 2)

        note = QLabel(
            "App phát /cmd_vel_dashboard; controller tính RPM FL/FR/RL/RR theo wheelbase và track width, "
            "sau đó tự co đồng đều theo giới hạn RPM đã cấu hình. Dải nhập rộng; tốc độ bánh vẫn "
            "bị giới hạn. Chỉ hoạt động ở chế độ ĐIỀU KHIỂN."
        )
        note.setWordWrap(True)
        hint(note)
        layout.addWidget(note, 8, 0, 1, 2)

        return box

    def inverse_kinematics_rpm(self) -> List[float]:
        fields = self.vehicle_fields
        return body_to_wheel_rpm(
            self.ik_vx.value(),
            self.ik_vy.value(),
            self.ik_wz.value(),
            fields["wheelbase_mm"].value() / 1000.0,
            fields["track_width_mm"].value() / 1000.0,
            fields["wheel_radius_mm"].value() / 1000.0,
            fields["max_rpm"].value(),
        )

    def update_inverse_kinematics_preview(self, _value=None) -> None:
        if not hasattr(self, "ik_wheel_rpm") or not self.vehicle_fields:
            return
        rpm = self.inverse_kinematics_rpm()
        self.ik_wheel_rpm.setText(
            " | ".join(f"{wheel} {value:+.1f}" for wheel, value in zip(WHEELS, rpm)) + " RPM"
        )
        fields = self.vehicle_fields
        mass = max(0.1, fields["mass_kg"].value())
        radius = max(1e-4, fields["wheel_radius_mm"].value() / 1000.0)
        torque_nm = fields["motor_torque_kgcm"].value() * 0.0980665
        utilization = fields["ik_torque_utilization"].value()
        accel = 4.0 * torque_nm * utilization / (mass * radius)
        self.ik_dynamic_model.setText(
            f"Mô hình động lực học IK: khối lượng {mass:.2f} kg | "
            f"mô-men định mức {fields['motor_torque_kgcm'].value():.2f} kg·cm/bánh | "
            f"gia tốc tịnh tiến giới hạn ước tính {accel:.2f} m/s² "
            f"(dùng {utilization * 100:.0f}% mô-men định mức)"
        )

    def start_inverse_kinematics(self) -> None:
        if self.mode != "MANUAL":
            self.statusBar().showMessage("Hãy chọn chế độ ĐIỀU KHIỂN trước khi chạy động học nghịch")
            return
        twist = (self.ik_vx.value(), self.ik_vy.value(), self.ik_wz.value())
        if max(abs(value) for value in twist) < 1e-6:
            self.stop_motion()
            self.statusBar().showMessage("Vận tốc IK đang bằng 0")
            return
        self.ik_auto_stop_timer.stop()
        self.ik_limited_twist = (0.0, 0.0, 0.0)
        self.ik_last_update = time.monotonic()
        self.active_motion = ("twist", twist)
        self.repeat_motion()
        self.motion_timer.start()

    def start_inverse_kinematics_timed(self) -> None:
        """Run the entered body twist for a fixed time, then stop automatically."""
        if self.mode != "MANUAL":
            self.statusBar().showMessage("Hãy chọn chế độ ĐIỀU KHIỂN trước khi chạy động học nghịch")
            return
        twist = (self.ik_vx.value(), self.ik_vy.value(), self.ik_wz.value())
        if max(abs(value) for value in twist) < 1e-6:
            self.stop_motion()
            self.statusBar().showMessage("Vận tốc IK đang bằng 0")
            return
        self.ik_auto_stop_timer.stop()
        duration_ms = int(self.ik_duration.value() * 1000)
        self.ik_limited_twist = (0.0, 0.0, 0.0)
        self.ik_last_update = time.monotonic()
        self.active_motion = ("twist", twist)
        self.repeat_motion()
        self.motion_timer.start()
        self.ik_auto_stop_timer.start(duration_ms)
        self.statusBar().showMessage(
            f"Đang chạy IK tự động trong {self.ik_duration.value():.1f} giây"
        )

    def update_manual_pwm_label(self, value: int) -> None:
        """Show the selected duty together with the 60 RPM drivetrain estimate."""
        max_rpm = 60.0
        wheel_radius_m = 0.040
        if self.vehicle_fields:
            max_rpm_field = self.vehicle_fields.get("max_rpm")
            radius_field = self.vehicle_fields.get("wheel_radius_mm")
            if max_rpm_field is not None:
                max_rpm = max_rpm_field.value()
            if radius_field is not None:
                wheel_radius_m = radius_field.value() / 1000.0
        estimated_rpm = pwm_to_rpm(value, max_rpm)          # ADR-039: 100 ≈ 30 rpm, 200 ≈ 60 rpm
        estimated_mps = rpm_to_mps(estimated_rpm, wheel_radius_m)
        self.pwm_value.setText(
            f"{value}  (~{estimated_rpm:.1f} RPM; {estimated_mps:.3f} m/s)"
        )
        self.ros.set_manual_pwm_limit(int(value))
        # Cùng một thanh cho tự hành AUTO (đồng bộ thanh AUTO ẩn + ô ở tab PID, gửi AUTO_PWM).
        if hasattr(self, "auto_pwm_main") and self.auto_pwm_main.value() != int(value):
            self.auto_pwm_main.setValue(int(value))
        if self.mode == "MANUAL":
            # Refresh joystick limits immediately when the operator moves the
            # manual PWM slider; previously this slider affected keys only.
            self._set_gamepad_enabled(self.gamepad_enabled)

    def build_drivetrain(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        self.wheel_table = QTableWidget(4, 7)
        self.wheel_table.setHorizontalHeaderLabels(
            ["Bánh", "Encoder count", "Góc (deg)", "Quãng đường (m)", "RPM đo", "RPM đặt", "PWM thực"]
        )
        self.wheel_table.verticalHeader().setVisible(False)
        self.wheel_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.wheel_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        for row, wheel in enumerate(WHEELS):
            for column in range(7):
                self.wheel_table.setItem(row, column, readonly_item(wheel if column == 0 else "-"))
        # Luôn đủ 4 hàng bánh.
        self.wheel_table.setMinimumHeight(self.wheel_table.horizontalHeader().sizeHint().height()
                                          + 4 * self.wheel_table.verticalHeader().defaultSectionSize() + 6)
        layout.addWidget(self.wheel_table)
        note = QLabel(
            "Góc encoder là góc tích lũy của bánh sau hộp số. RPM đặt/PWM lấy từ STM32; "
            "RPM đo và encoder lấy từ ESP32. Cần hiệu chỉnh ENCDIR trước khi bật PID."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        reset_row = QHBoxLayout()
        reset_button = QPushButton("Reset bộ đếm encoder về 0")
        set_role(reset_button, "warning")
        reset_button.clicked.connect(self.reset_encoder_counters)
        reset_row.addWidget(reset_button)
        reset_row.addStretch()
        layout.addLayout(reset_row)

        cpr_box = QGroupBox("CPR encoder theo từng bánh (count / vòng bánh)")
        cpr_layout = QGridLayout(cpr_box)
        saved_cpr = load_encoder_cpr(fallback=DEFAULT_ENCODER_CPR)
        for column, wheel in enumerate(WHEELS):
            cpr_layout.addWidget(QLabel(wheel), 0, column)
            field = self.make_float(50, 100000, saved_cpr[column], decimals=2)
            field.setSingleStep(0.01)
            field.valueChanged.connect(self.mark_encoder_cpr_dirty)
            self.encoder_cpr_fields[wheel] = field
            cpr_layout.addWidget(field, 1, column)
        cpr_buttons = QHBoxLayout()
        save_cpr_button = QPushButton("Lưu CPR")
        set_role(save_cpr_button, "primary")
        save_cpr_button.clicked.connect(self.save_encoder_cpr)
        reset_cpr_button = QPushButton("Xóa CPR tùy chỉnh / khôi phục mặc định")
        reset_cpr_button.clicked.connect(self.reset_encoder_cpr)
        cpr_buttons.addWidget(save_cpr_button)
        cpr_buttons.addWidget(reset_cpr_button)
        cpr_layout.addLayout(cpr_buttons, 2, 0, 1, 4)
        cpr_note = QLabel(
            "Nhập số count đo được cho một vòng trục ra của từng bánh. CPR được lưu trên máy chạy app "
            "và dùng lại ở lần mở sau; thay đổi sẽ cập nhật odometry và đồng bộ xuống ESP32."
        )
        cpr_note.setWordWrap(True)
        cpr_layout.addWidget(cpr_note, 3, 0, 1, 4)
        layout.addWidget(cpr_box)

        polarity_box = QGroupBox("Chiều quay motor theo từng bánh")
        polarity_layout = QGridLayout(polarity_box)
        saved_polarity = load_motor_polarity()
        for column, (wheel, polarity) in enumerate(zip(WHEELS, saved_polarity)):
            check = QCheckBox(f"{wheel}: đảo chiều")
            check.setChecked(polarity < 0)
            self.motor_polarity_checks[wheel] = check
            polarity_layout.addWidget(check, 0, column)
        polarity_note = QLabel(
            "Chỉ đổi dấu khi đã kiểm tra chiều quay bánh khi kê xe khỏi sàn. Cấu hình này đảo lệnh motor, "
            "không đảo encoder. Đi ngang phải (ROS vy âm) cần FL/RR cùng dấu và FR/RL dấu ngược; "
            "đây là dấu RPM mục tiêu, không phải trạng thái checkbox."
        )
        polarity_note.setWordWrap(True)
        polarity_layout.addWidget(polarity_note, 1, 0, 1, 4)
        polarity_buttons = QHBoxLayout()
        save_polarity = QPushButton("Lưu chiều motor")
        save_polarity.clicked.connect(self.save_motor_polarity)
        reset_polarity = QPushButton("Đặt tất cả cùng chiều mặc định")
        reset_polarity.clicked.connect(self.reset_motor_polarity)
        polarity_buttons.addWidget(save_polarity)
        polarity_buttons.addWidget(reset_polarity)
        polarity_layout.addLayout(polarity_buttons, 2, 0, 1, 4)
        layout.addWidget(polarity_box)
        return page

    def save_motor_polarity(self) -> None:
        values = [-1 if self.motor_polarity_checks[wheel].isChecked() else 1 for wheel in WHEELS]
        self.ros.send_command("controller", "MOTORPOL4," + ",".join(map(str, values)))
        self.statusBar().showMessage(
            "Đã gửi và lưu chiều motor FL/FR/RL/RR=" + "/".join(map(str, values))
            + "; STM32 sẽ nhận cấu hình qua heartbeat.", 8000
        )

    def reset_motor_polarity(self) -> None:
        for wheel, value in zip(WHEELS, DEFAULT_MOTOR_POLARITY):
            self.motor_polarity_checks[wheel].setChecked(value < 0)
        self.save_motor_polarity()

    def mark_encoder_cpr_dirty(self, _value) -> None:
        self.encoder_cpr_dirty = True

    def set_encoder_cpr_fields(self, values) -> None:
        values = validate_encoder_cpr(values)
        for wheel, value in zip(WHEELS, values):
            field = self.encoder_cpr_fields[wheel]
            field.blockSignals(True)
            field.setValue(value)
            field.blockSignals(False)
        self.encoder_cpr_dirty = False

    def save_encoder_cpr(self) -> None:
        try:
            values = validate_encoder_cpr(self.encoder_cpr_fields[wheel].value() for wheel in WHEELS)
            save_encoder_cpr(values)
        except (ValueError, OSError) as exc:
            QMessageBox.critical(self, "Lưu CPR thất bại", str(exc))
            return
        command = "CPR4," + ",".join(f"{value:g}" for value in values)
        self.ros.send_command("controller", command)
        self.encoder_cpr_dirty = False
        self.statusBar().showMessage(
            "Đã lưu CPR FL/FR/RL/RR=" + "/".join(f"{value:g}" for value in values)
            + " count/vòng; controller sẽ đồng bộ xuống ESP32.", 8000
        )

    def reset_encoder_cpr(self) -> None:
        reply = QMessageBox.question(
            self, "Khôi phục CPR mặc định",
            "Xóa CPR tùy chỉnh đã lưu và dùng lại CPR mặc định trong cấu hình ROS?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        try:
            delete_encoder_cpr()
        except OSError as exc:
            QMessageBox.critical(self, "Xóa CPR thất bại", str(exc))
            return
        self.set_encoder_cpr_fields(DEFAULT_ENCODER_CPR)
        self.ros.send_command("controller", "CPR_RESET")
        self.statusBar().showMessage("Đã xóa CPR tùy chỉnh; đang dùng giá trị mặc định.", 6000)

    def make_float(self, minimum, maximum, value, decimals=3, suffix="") -> QDoubleSpinBox:
        field = QDoubleSpinBox()
        field.setRange(minimum, maximum)
        field.setDecimals(decimals)
        field.setValue(value)
        field.setSuffix(suffix)
        field.setKeyboardTracking(False)
        return field

    def make_pwm_slider(self, default: int):
        """Slider PWM 100–200 kèm label hiển thị giá trị hiện tại."""
        slider = QSlider(Qt.Horizontal)
        slider.setRange(PWM_OPERATIONAL_MIN, PWM_OPERATIONAL_MAX)
        slider.setValue(default)
        slider.setSingleStep(5)
        slider.setPageStep(10)
        label = QLabel(str(default))
        label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        label.setMinimumWidth(34)
        slider.valueChanged.connect(lambda value, target=label: target.setText(str(value)))
        return slider, label

    def on_auto_pwm_main_changed(self, value: int) -> None:
        self.auto_pwm_main_label.setText(str(value))
        if hasattr(self, "auto_pwm") and self.auto_pwm.value() != value:
            self.auto_pwm.blockSignals(True)
            self.auto_pwm.setValue(value)
            self.auto_pwm.blockSignals(False)
            self.auto_pwm_label.setText(str(value))
        self.ros.send_command("esp32", f"AUTO_PWM,{int(value)}")

    def on_auto_pwm_tuning_changed(self, value: int) -> None:
        self.auto_pwm_label.setText(str(value))
        if hasattr(self, "pwm_slider") and self.pwm_slider.value() != int(value):
            self.pwm_slider.setValue(int(value))      # ADR-039: một thanh PWM tự do cho cả AUTO
        if hasattr(self, "auto_pwm_main") and self.auto_pwm_main.value() != value:
            self.auto_pwm_main.blockSignals(True)
            self.auto_pwm_main.setValue(value)
            self.auto_pwm_main.blockSignals(False)
            self.auto_pwm_main_label.setText(str(value))
        self.ros.send_command("esp32", f"AUTO_PWM,{int(value)}")

    def build_configuration(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        box = QGroupBox("Thông số cơ khí và encoder")
        form = QFormLayout(box)
        specs = [
            ("mass_kg", "Khối lượng toàn xe", 0.1, 100.0, 4.6, 2, " kg"),
            ("motor_torque_kgcm", "Mô-men định mức motor (mỗi bánh, 12V)", 0.1, 10.0, 2.7, 2, " kg·cm"),
            ("ik_torque_utilization", "Tỷ lệ mô-men dùng cho gia tốc IK", 0.05, 0.50, 0.15, 2, ""),
            ("wheel_diameter_mm", "Đường kính bánh", 1.0, 500.0, 80.0, 2, " mm"),
            ("wheel_radius_mm", "Bán kính bánh", 0.5, 250.0, 40.0, 2, " mm"),
            ("chassis_length_mm", "Chiều dài tấm khung (DXF)", 1.0, 2000.0, 360.0, 2, " mm"),
            ("chassis_width_mm", "Chiều rộng tấm khung (DXF)", 1.0, 2000.0, 260.0, 2, " mm"),
            ("wheelbase_mm", "Wheelbase — tâm bánh trước/sau", 1.0, 2000.0, 237.958, 3, " mm"),
            ("track_width_mm", "Track width — tâm bánh trái/phải", 1.0, 2000.0, 209.557, 3, " mm"),
            ("encoder_ppr", "Encoder PPR trục motor", 1.0, 10000.0, 11.0, 2, ""),
            ("gear_ratio", "Tỷ số truyền hộp số", 1.0, 1000.0, 103.0, 2, ":1"),
            ("max_rpm", "RPM trục ra tối đa (không tải)", 1.0, 10000.0, 60.0, 1, " rpm"),
        ]
        # ADR-044: giá trị lấy từ ~/.config/mecanum_robot/vehicle.yaml (nguồn chung); thiếu file ⇒ mặc định robot.yaml.
        from . import vehicle_store
        stored = vehicle_store.load()
        stored_ui = {
            "mass_kg": stored["mass_kg"], "motor_torque_kgcm": stored["motor_torque_kgcm"],
            "ik_torque_utilization": stored["ik_torque_utilization"], "wheel_diameter_mm": stored["wheel_diameter_m"] * 1000.0,
            "wheel_radius_mm": stored["wheel_diameter_m"] * 500.0, "chassis_length_mm": stored["chassis_length_m"] * 1000.0,
            "chassis_width_mm": stored["chassis_width_m"] * 1000.0, "wheelbase_mm": stored["wheelbase_m"] * 1000.0,
            "track_width_mm": stored["track_width_m"] * 1000.0, "encoder_ppr": stored["encoder_ppr_motor"],
            "gear_ratio": stored["gear_ratio"], "max_rpm": stored["max_motor_rpm"],
        }
        for key, label, low, high, value, decimals, suffix in specs:
            field = self.make_float(low, high, stored_ui.get(key, value), decimals, suffix)
            self.vehicle_fields[key] = field
            form.addRow(label, field)
        self.vehicle_fields["wheel_diameter_mm"].valueChanged.connect(
            lambda value: self.vehicle_fields["wheel_radius_mm"].setValue(value / 2.0)
        )
        self.vehicle_fields["wheel_radius_mm"].valueChanged.connect(
            lambda value: self.vehicle_fields["wheel_diameter_mm"].setValue(value * 2.0)
        )
        self.vehicle_fields["wheel_radius_mm"].valueChanged.connect(
            lambda _value: self.update_manual_pwm_label(self.pwm_slider.value())
        )
        self.vehicle_fields["max_rpm"].valueChanged.connect(
            lambda _value: self.update_manual_pwm_label(self.pwm_slider.value())
        )
        for key in (
            "mass_kg", "motor_torque_kgcm", "ik_torque_utilization",
            "chassis_length_mm", "chassis_width_mm", "wheel_radius_mm",
            "wheelbase_mm", "track_width_mm", "max_rpm",
        ):
            self.vehicle_fields[key].valueChanged.connect(self.update_inverse_kinematics_preview)
        layout.addWidget(box)
        warning = QLabel(
            "Động học bánh dùng kích thước và giới hạn RPM. Gia tốc IK còn dùng khối lượng, "
            "mô-men motor và tỷ lệ mô-men an toàn; mặc định 2,7 kg·cm/bánh là mức định mức "
            "tham khảo cho bản 12V, 1:103, 60 RPM. Kiểm tra đúng phiên bản motor trước khi tăng tỷ lệ mô-men."
        )
        warning.setWordWrap(True)
        warning.setStyleSheet("background:#fff4d6; color:#5c3d00; border:1px solid #e0b252; padding:10px; border-radius:5px")
        layout.addWidget(warning)
        apply_button = QPushButton("Áp dụng && lưu thông số (ESP32, STM32, odometry, Nav2, AI)")
        set_role(apply_button, "primary")
        apply_button.clicked.connect(self.apply_vehicle)
        layout.addWidget(apply_button)
        self.vehicle_usage = QLabel()
        self.vehicle_usage.setWordWrap(True)
        hint(self.vehicle_usage)
        layout.addWidget(self.vehicle_usage)
        self.refresh_vehicle_usage()
        layout.addStretch()
        return page

    def build_tuning(self) -> QWidget:
        content = QWidget()
        layout = QVBoxLayout(content)
        pid_box = QGroupBox("PID tốc độ chung cho toàn xe")
        pid_layout = QGridLayout(pid_box)
        for column, label in enumerate(("Kp", "Ki", "Kd", "Trim PWM chung")):
            pid_layout.addWidget(QLabel(label), 0, column)
        for column, key in enumerate(("kp", "ki", "kd")):
            field = self.make_float(0.0, 100.0, 0.0, 5)
            self.pid_fields[key] = field
            pid_layout.addWidget(field, 1, column)
        self.trim_field = QSpinBox()
        self.trim_field.setRange(-100, 100)
        pid_layout.addWidget(self.trim_field, 1, 3)
        pid_layout.addWidget(QLabel("Cùng Kp/Ki/Kd và trim được áp dụng đồng đều cho FL, FR, RL, RR."), 2, 0, 1, 4)
        self.ccc_enabled = QCheckBox("Bật Cross-Coupling Control")
        self.ccc_enabled.setChecked(True)
        self.ccc_gain = self.make_float(0.0, 1.0, 0.20, decimals=3)
        self.ccc_gain.setSingleStep(0.05)
        pid_layout.addWidget(QLabel("CCC gain (0–1)"), 3, 0)
        pid_layout.addWidget(self.ccc_gain, 3, 1)
        pid_layout.addWidget(self.ccc_enabled, 3, 2, 1, 2)
        pid_layout.addWidget(
            QLabel("CCC cân bằng sai số tốc độ tương đối giữa các bánh đang chạy; không ép mọi bánh cùng RPM."),
            4, 0, 1, 4,
        )
        self.pid_enabled = QCheckBox("Bật PID sau khi đã xác nhận đúng chiều encoder")
        apply_pid = QPushButton("Áp dụng PID toàn xe")
        apply_pid.clicked.connect(self.apply_pid)
        pid_layout.addWidget(self.pid_enabled, 5, 0, 1, 2)
        pid_layout.addWidget(apply_pid, 5, 2, 1, 2)
        layout.addWidget(pid_box)

        wheel_pid_box = QGroupBox("PID riêng cho từng bánh (STM32 PIDW)")
        wheel_pid_layout = QGridLayout(wheel_pid_box)
        wheel_pid_layout.addWidget(QLabel("Bánh"), 0, 0)
        for column, label in enumerate(("Kp", "Ki", "Kd"), start=1):
            wheel_pid_layout.addWidget(QLabel(label), 0, column)
        for row, wheel in enumerate(WHEELS, start=1):
            wheel_pid_layout.addWidget(QLabel(wheel), row, 0)
            self.wheel_pid_fields[wheel] = {}
            for column, key in enumerate(("kp", "ki", "kd"), start=1):
                field = self.make_float(0.0, 100.0, 0.0, 5)
                field.valueChanged.connect(self.mark_wheel_pid_dirty)
                self.wheel_pid_fields[wheel][key] = field
                wheel_pid_layout.addWidget(field, row, column)
        save_wheel_pid = QPushButton("Lưu PID từng bánh (PIDW)")
        set_role(save_wheel_pid, "primary")
        save_wheel_pid.clicked.connect(self.save_wheel_pid)
        read_wheel_pid = QPushButton("Đọc lại PID từ STM32")
        read_wheel_pid.clicked.connect(self.read_wheel_pid)
        wheel_pid_layout.addWidget(save_wheel_pid, 5, 0, 1, 2)
        wheel_pid_layout.addWidget(read_wheel_pid, 5, 2, 1, 2)
        wheel_pid_layout.addWidget(
            QLabel(
                "Mỗi bánh có Kp/Ki/Kd riêng; bấm Lưu để gửi PIDW,FL/FR/RL/RR. "
                "Giá trị sẽ tự hiển thị theo telemetry STM32 cho tới khi bạn sửa."
            ),
            6, 0, 1, 4,
        )
        layout.addWidget(wheel_pid_box)

        correction_box = QGroupBox("Vòng hiệu chỉnh tự động (heading-hold IMU && trim tự học)")
        correction_layout = QVBoxLayout(correction_box)
        self.correction_status = QLabel("Chưa nhận trạng thái từ lõi robot")
        self.correction_status.setWordWrap(True)
        self.correction_status.setStyleSheet(
            f"font-family:monospace; padding:6px; background:#f1f4f7; color:{ui_theme.TEXT}; "
            f"border:1px solid {ui_theme.BORDER}; border-radius:6px"
        )
        correction_layout.addWidget(self.correction_status)
        correction_buttons = QHBoxLayout()
        reset_trim = QPushButton("Xóa trim tự học (TRIM_RESET)")
        reset_trim.clicked.connect(
            lambda: self.ros.send_command("controller", "TRIM_RESET")
        )
        correction_buttons.addWidget(reset_trim)
        correction_buttons.addStretch()
        correction_layout.addLayout(correction_buttons)
        correction_layout.addWidget(
            QLabel(
                "Lõi robot tự bật CCC sau khi khóa đủ chiều encoder, tự bù hướng bằng "
                "yaw IMU khi đi thẳng/ngang/chéo, và tự học PWM trim khi encoder các "
                "bánh lệch nhau quá 5% trong lệnh cùng tốc độ. Trim được lưu vào ~/.config/mecanum_robot/."
            )
        )
        layout.addWidget(correction_box)

        sensor_box = QGroupBox("Ngưỡng tránh vật cản (cm)")
        sensor_layout = QGridLayout(sensor_box)
        sensor_layout.addWidget(QLabel("Cảm biến"), 0, 0)
        sensor_layout.addWidget(QLabel("Giảm tốc"), 0, 1)
        sensor_layout.addWidget(QLabel("Dừng"), 0, 2)
        defaults = (("FRONT", 45, 25), ("LEFT", 30, 18), ("RIGHT", 30, 18), ("REAR", 35, 20))
        for row, (name, brake, stop) in enumerate(defaults, start=1):
            sensor_layout.addWidget(QLabel(name), row, 0)
            brake_field = self.make_float(2, 300, brake, 1, " cm")
            stop_field = self.make_float(2, 300, stop, 1, " cm")
            self.sensor_fields[name] = [brake_field, stop_field]
            sensor_layout.addWidget(brake_field, row, 1)
            sensor_layout.addWidget(stop_field, row, 2)
        self.auto_pwm, self.auto_pwm_label = self.make_pwm_slider(PWM_AUTO_DEFAULT)
        self.auto_pwm.valueChanged.connect(self.on_auto_pwm_tuning_changed)
        self.auto_min_pwm, self.auto_min_pwm_label = self.make_pwm_slider(PWM_OPERATIONAL_MIN)
        self.auto_reverse_pwm, self.auto_reverse_pwm_label = self.make_pwm_slider(PWM_REVERSE_DEFAULT)
        self.auto_reverse_time = QDoubleSpinBox()
        self.auto_reverse_time.setRange(0.2, 5.0)
        self.auto_reverse_time.setDecimals(1)
        self.auto_reverse_time.setSingleStep(0.1)
        self.auto_reverse_time.setValue(0.8)
        self.auto_reverse_time.setSuffix(" s")
        self.servo_left = QSpinBox(); self.servo_left.setRange(90, 180); self.servo_left.setValue(170)
        self.servo_center = QSpinBox(); self.servo_center.setRange(0, 180); self.servo_center.setValue(90)
        self.servo_right = QSpinBox(); self.servo_right.setRange(0, 90); self.servo_right.setValue(10)
        sensor_layout.addWidget(QLabel("AUTO PWM / PWM tối thiểu (100–200)"), 5, 0)
        auto_row = QHBoxLayout()
        auto_row.addWidget(self.auto_pwm, 1)
        auto_row.addWidget(self.auto_pwm_label)
        auto_row.addWidget(self.auto_min_pwm, 1)
        auto_row.addWidget(self.auto_min_pwm_label)
        sensor_layout.addLayout(auto_row, 5, 1, 1, 2)
        sensor_layout.addWidget(QLabel("Lùi thoát đường cụt: PWM 100–200 / thời gian"), 6, 0)
        reverse_row = QHBoxLayout()
        reverse_row.addWidget(self.auto_reverse_pwm, 1)
        reverse_row.addWidget(self.auto_reverse_pwm_label)
        reverse_row.addWidget(self.auto_reverse_time)
        sensor_layout.addLayout(reverse_row, 6, 1, 1, 2)
        sensor_layout.addWidget(QLabel("Servo trái / giữa / phải"), 7, 0)
        servo_row = QHBoxLayout()
        for field in (self.servo_left, self.servo_center, self.servo_right):
            servo_row.addWidget(field)
        sensor_layout.addLayout(servo_row, 7, 1, 1, 2)
        apply_sensors = QPushButton("Gửi cấu hình tránh vật cản")
        apply_sensors.clicked.connect(self.apply_sensors)
        sensor_layout.addWidget(apply_sensors, 8, 0, 1, 3)
        layout.addWidget(sensor_box)
        layout.addStretch()

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(content)
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.addWidget(scroll)
        return page


    def build_calibration(self) -> QWidget:
        """Tab hiệu chỉnh phần cứng từng bánh.

        Manual PWM: đẩy PWM thô `-255..255` thẳng xuống từng bánh qua lệnh
        ``PWM4`` (STM32 ``CONTROL_DIRECT``) để kiểm tra chiều quay, độ bền và
        điểm chết của từng động cơ — hoàn toàn bỏ qua mọi vòng kín.
        Speed Control: nhập RPM mục tiêu từng bánh, lõi robot sẽ tự đóng vòng
        (PID/CCC trên STM32) để encoder đuổi tới RPM đó; encoder thực đo được
        hiển thị ngay bên dưới để so sánh với mục tiêu.
        """
        content = QWidget()
        layout = QVBoxLayout(content)

        # ---------- Manual PWM ----------
        manual_box = QGroupBox("Manual PWM — chỉnh PWM thô từng bánh (kiểm tra phần cứng)")
        manual_layout = QVBoxLayout(manual_box)
        manual_layout.addWidget(
            QLabel(
                "Đẩy PWM thô `-255..255` thẳng xuống từng bánh (lệnh PWM4). "
                "Dùng để xác định chiều quay đúng, bánh nào yếu/kẹt, điểm chết động cơ. "
                "Không qua vòng kín — giữ nguyên khi đang chỉnh để quan sát, bấm Dừng để thoát."
            )
        )
        pwm_grid = QGridLayout()
        pwm_grid.addWidget(QLabel("Bánh"), 0, 0)
        pwm_grid.addWidget(QLabel("PWM (-255..255)"), 0, 1)
        pwm_grid.addWidget(QLabel("RPM thực đo"), 0, 2)
        for row, wheel in enumerate(("FL", "FR", "RL", "RR"), start=1):
            pwm_grid.addWidget(QLabel(wheel), row, 0)
            pwm_field = QSpinBox()
            pwm_field.setRange(-255, 255)
            pwm_field.setValue(0)
            pwm_field.setKeyboardTracking(False)
            self.cal_pwm_fields[wheel] = pwm_field
            pwm_grid.addWidget(pwm_field, row, 1)
            rpm_label = QLabel("--")
            rpm_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.cal_rpm_labels[f"pwm_{wheel}"] = rpm_label
            pwm_grid.addWidget(rpm_label, row, 2)
        manual_layout.addLayout(pwm_grid)
        pwm_buttons = QHBoxLayout()
        apply_pwm = QPushButton("Áp dụng PWM bốn bánh")
        set_role(apply_pwm, "warning")
        apply_pwm.clicked.connect(self.apply_manual_pwm)
        stop_pwm = QPushButton("Dừng (PWM = 0)")
        stop_pwm.clicked.connect(self.stop_manual_pwm)
        pwm_buttons.addWidget(apply_pwm)
        pwm_buttons.addWidget(stop_pwm)
        pwm_buttons.addStretch()
        manual_layout.addLayout(pwm_buttons)
        layout.addWidget(manual_box)

        # ---------- Speed Control ----------
        speed_box = QGroupBox("Speed Control — nhập RPM mục tiêu, thuật toán tự điều chỉnh PWM")
        speed_layout = QVBoxLayout(speed_box)
        speed_layout.addWidget(
            QLabel(
                "Nhập RPM mục tiêu từng bánh; lõi robot tự đóng vòng (PID/CCC trên STM32) "
                "để encoder đuổi theo mục tiêu và tự điều chỉnh PWM. "
                "Cột 'RPM thực đo' là tốc độ động cơ đang chạy thật — so với mục tiêu để "
                "kiểm tra độ chính xác của từng bánh."
            )
        )
        speed_grid = QGridLayout()
        speed_grid.addWidget(QLabel("Bánh"), 0, 0)
        speed_grid.addWidget(QLabel("RPM mục tiêu"), 0, 1)
        speed_grid.addWidget(QLabel("RPM thực đo"), 0, 2)
        speed_grid.addWidget(QLabel("Lệch (mục tiêu - thực)"), 0, 3)
        for row, wheel in enumerate(("FL", "FR", "RL", "RR"), start=1):
            speed_grid.addWidget(QLabel(wheel), row, 0)
            target = self.make_float(-60.0, 60.0, 0.0, 1, " rpm")
            self.cal_rpm_targets[wheel] = target
            speed_grid.addWidget(target, row, 1)
            measured = QLabel("--")
            measured.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.cal_rpm_labels[f"meas_{wheel}"] = measured
            speed_grid.addWidget(measured, row, 2)
            error = QLabel("--")
            error.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.cal_rpm_labels[f"err_{wheel}"] = error
            speed_grid.addWidget(error, row, 3)
        speed_layout.addLayout(speed_grid)
        speed_buttons = QHBoxLayout()
        apply_speed = QPushButton("Áp dụng RPM bốn bánh (đóng vòng)")
        set_role(apply_speed, "success")
        apply_speed.clicked.connect(self.apply_speed_control)
        stop_speed = QPushButton("Dừng (RPM = 0)")
        stop_speed.clicked.connect(self.stop_speed_control)
        speed_buttons.addWidget(apply_speed)
        speed_buttons.addWidget(stop_speed)
        speed_buttons.addStretch()
        speed_layout.addLayout(speed_buttons)
        self.cal_status = QLabel("Trạng thái: —")
        self.cal_status.setWordWrap(True)
        self.cal_status.setStyleSheet(
            f"font-family:monospace; padding:6px; background:#f1f4f7; color:{ui_theme.TEXT}; "
            f"border:1px solid {ui_theme.BORDER}; border-radius:6px"
        )
        speed_layout.addWidget(self.cal_status)
        speed_layout.addWidget(
            QLabel(
                "Đóng vòng cần feedback encoder còn mới và chiều encoder đã khóa đúng "
                "(PIDEN). Nếu xe kê lên, encoder quay nhưng không tải — hãy đặt xe xuống đất."
            )
        )
        layout.addWidget(speed_box)
        layout.addStretch()

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(content)
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.addWidget(scroll)
        return page

    def _calibration_guard(self) -> bool:
        """Chỉ cho hiệu chỉnh khi đang ở chế độ ĐIỀU KHIỂN."""
        if self.mode != "MANUAL":
            self.statusBar().showMessage("Hãy chọn chế độ ĐIỀU KHIỂN trước khi hiệu chỉnh", 5000)
            return False
        return True

    def apply_manual_pwm(self) -> None:
        """Đẩy PWM thô của 4 bánh xuống STM32 (PWM4, CONTROL_DIRECT)."""
        if not self._calibration_guard():
            return
        values = ",".join(str(self.cal_pwm_fields[w].value()) for w in ("FL", "FR", "RL", "RR"))
        self.ros.send_command("stm32", f"PWM4,{values}")
        self.cal_speed_active = False
        self.cal_pwm_active = True
        self.statusBar().showMessage(
            f"Đã áp dụng Manual PWM FL/FR/RL/RR = {values} (PWM4, bỏ qua vòng kín).", 5000
        )

    def stop_manual_pwm(self) -> None:
        for field in self.cal_pwm_fields.values():
            field.setValue(0)
        self.ros.send_command("stm32", "PWM4,0,0,0,0")
        self.cal_pwm_active = False
        self.statusBar().showMessage("Đã đặt Manual PWM = 0 cho cả bốn bánh.", 4000)

    def apply_speed_control(self) -> None:
        """Đóng vòng theo RPM mục tiêu từng bánh qua WHEELRPM + PIDEN."""
        if not self._calibration_guard():
            return
        values = ",".join(f"{self.cal_rpm_targets[w].value():.1f}" for w in ("FL", "FR", "RL", "RR"))
        # WHEELRPM đặt RPM mục tiêu và chọn CONTROL_WHEEL_RPM; PIDEN đóng vòng
        # để CCC/PID tự điều chỉnh PWM đuổi theo mục tiêu.
        self.ros.send_command("stm32", f"WHEELRPM,MANUAL,{values}")
        self.ros.send_command("stm32", "PIDEN,1")
        self.cal_pwm_active = False
        self.cal_speed_active = True
        self.statusBar().showMessage(
            f"Đã đóng vòng theo RPM mục tiêu FL/FR/RL/RR = {values} (WHEELRPM + PIDEN).", 5000
        )

    def stop_speed_control(self) -> None:
        for field in self.cal_rpm_targets.values():
            field.setValue(0.0)
        self.ros.send_command("stm32", "WHEELRPM,MANUAL,0.0,0.0,0.0,0.0")
        self.ros.send_command("stm32", "PIDEN,0")
        self.cal_speed_active = False
        self.statusBar().showMessage("Đã đặt RPM mục tiêu = 0 và tắt vòng kín.", 4000)

    def set_mode(self, mode: str) -> None:
        mode = str(mode).upper()
        if mode not in ("STOP", "MANUAL", "MIT", "AUTO", "NAV", "NL"):
            return
        if mode != "NAV" and getattr(self, "motion_test_active", False):
            self.stop_motion_test(message="Đã dừng kiểm thử vì rời chế độ NAV.")
        # A delivery loop owns the Nav2 goal stream for multiple rounds. Revoke
        # that owner before granting manual/AUTO/STOP, so a delayed waypoint
        # result cannot silently reacquire NAV after an operator handoff.
        if mode != "NAV" and getattr(self, "delivery_loop_active", False):
            self.stop_delivery_loop()
        self.pressed_directions.clear()
        if mode == self.mode and mode != "STOP":
            # A node or MCU may have restarted and fallen back to STOP while
            # the dashboard retained its selected owner. Reassert every active
            # mode, including NAV, before returning from a repeated selection.
            if mode in ("MANUAL", "MIT", "AUTO", "NAV", "NL"):
                self.ros.send_command("both", f"MODE,{mode}")
                self.ros.set_control_mode(mode)
                self.ros.set_mit_enabled(mode == "MIT")
            self._set_gamepad_enabled(mode == "MANUAL")
            return

        # Quiesce every old motion source before granting the new one. Nav2
        # and the controller's AUTO avoidance both issue movement commands;
        # only one may own the base at a time.
        self.stop_motion()
        self._set_gamepad_enabled(False)
        # Revoke the old motor owner before waiting for any launch process to
        # shut down. The controller drops late /cmd_vel and teleop samples as
        # soon as this STOP command reaches its single arbitration gate.
        self.ros.send_command("both", "STOP")
        self.ros.set_control_mode("STOP")
        self.ros.set_mit_enabled(False)
        self.mode = "STOP"
        self.mode_status.setText("MODE: STOP")
        self._highlight_mode("STOP")
        if mode != "NAV" and self._launch_alive("navigation"):
            self._stop_nav2_process()
        if mode != "STOP":
            self.ros.send_command("both", f"MODE,{mode}")
            self.ros.set_control_mode(mode)
            self.ros.set_mit_enabled(mode == "MIT")
        self.mode = mode
        self.mode_status.setText(f"MODE: {mode}")
        self._highlight_mode(mode)
        if mode == "MANUAL":
            # Enable teleop after the controller has received STOP then
            # MANUAL, so a held deadman cannot race the mode transition.
            self._set_gamepad_enabled(True)
        elif mode == "MIT":
            self.statusBar().showMessage(
                "Đã cấp quyền riêng cho MIT; tay cầm, dashboard và Nav2 đã bị khóa.",
                6000,
            )

    def on_mit_enable_request(self, enabled: bool) -> None:
        """Route phone enable/disable requests through the dashboard arbiter."""
        requested_mode = "MIT" if enabled else "STOP"
        if enabled or self.mode == "MIT":
            self.set_mode(requested_mode)

    def _set_gamepad_enabled(self, enabled: bool) -> None:
        """Publish the teleop interlock state, constrained by MANUAL ownership."""
        self.gamepad_enabled = bool(enabled) and self.mode == "MANUAL"
        max_rpm = 60.0
        radius_m = 0.040
        half_span_m = 0.2237575
        if self.vehicle_fields:
            max_rpm = self.vehicle_fields["max_rpm"].value()
            radius_m = self.vehicle_fields["wheel_radius_mm"].value() / 1000.0
            half_span_m = max(
                1e-6,
                (self.vehicle_fields["wheelbase_mm"].value()
                 + self.vehicle_fields["track_width_mm"].value()) / 2000.0,
            )
        pwm_scale = pwm_fraction(self.pwm_slider.value() if hasattr(self, "pwm_slider") else MANUAL_PWM_MIN)
        max_wheel_speed = max_rpm * (2.0 * math.pi * radius_m) / 60.0
        self.ros.send_gamepad(
            self.gamepad_enabled,
            scale_linear_x=max_wheel_speed * pwm_scale,
            scale_linear_y=max_wheel_speed * pwm_scale,
            scale_angular_yaw=(max_wheel_speed / half_span_m) * pwm_scale,
        )
        self.gamepad_command_last_sent = time.monotonic()

    def request_control_mode(self, mode: str) -> None:
        """Route the header buttons through the mode-specific safety checks."""
        mode = str(mode).upper()
        if mode == "NAV":
            self.start_nav2()
        elif mode == "NL":
            self.start_ai_assistant()
        else:
            if mode == "STOP":
                # ADR-030: nút đỏ DỪNG KHẨN cũng tắt trợ lý AI (node gỡ model khỏi GPU).
                self.set_ai_enabled(False)
            self.set_mode(mode)

    def on_nav_speed_changed(self, percent: int) -> None:
        """Update the Nav2 command speed limit without changing manual drive."""
        self.nav_speed_value.setText(f"{int(percent)}%")
        self.ros.set_nav_speed_scale(percent)
        self.update_nav_speed_summary()

    def on_nav_pwm_changed(self, pwm: int) -> None:
        """Set the PWM ceiling for Nav2 only; manual motor commands are separate."""
        value = max(NAV_PWM_OPERATIONAL_MIN, min(MANUAL_PWM_MAX, int(pwm)))
        rpm = pwm_to_rpm(value)
        mps = rpm_to_mps(rpm, 0.040)
        self.nav_pwm_value.setText(f"{value}/200 ≈ {rpm:.0f} rpm ≈ {mps:.3f} m/s")
        self.ros.set_nav_pwm_limit(value)
        self.update_nav_speed_summary()

    def on_nav_motion_limits_changed(self, *_args) -> None:
        """Send the editable Nav2 velocity limits to the robot controller."""
        self.ros.set_nav_speed_limits(
            self.nav_speed_xy.value(),
            self.nav_speed_lateral.value(),
            self.nav_speed_rotation.value(),
        )
        self.update_nav_speed_summary()

    def update_nav_speed_summary(self) -> None:
        """Show the effective caps after speed and firmware PWM scaling."""
        if not hasattr(self, "nav_speed_effective"):
            return
        # The installed STM32 firmware advertises 200 as its full usable Nav2
        # PWM range. Values above 200 are accepted by the UI but clamped by the
        # firmware, so using /255 here incorrectly showed 200 as only 78% even
        # though the controller correctly treated it as full scale.
        pwm_scale = min(1.0, self.nav_pwm_slider.value() / 200.0)
        rpm = pwm_to_rpm(self.nav_pwm_slider.value())
        mps = rpm_to_mps(rpm, 0.040)
        self.nav_speed_effective.setText(
            f"Đang áp dụng: PWM {self.nav_pwm_slider.value()}/200 "
            f"→ tốc độ tối đa ≈ {mps:.3f} m/s ({rpm:.0f} rpm). "
            "Vận tốc thực tế do Nav2/costmap quyết định; đường thẳng dài có thể đạt gần mức này."
        )

    def start_move(self, angle: float) -> None:
        if self.mode != "MANUAL":
            self.statusBar().showMessage("Hãy chọn chế độ ĐIỀU KHIỂN trước")
            return
        self.active_motion = ("move", angle)
        self.repeat_motion()
        self.motion_timer.start()

    def start_rotation(self, direction: float) -> None:
        if self.mode != "MANUAL":
            self.statusBar().showMessage("Hãy chọn chế độ ĐIỀU KHIỂN trước")
            return
        self.active_motion = ("rotate", direction)
        self.repeat_motion()
        self.motion_timer.start()

    def repeat_motion(self) -> None:
        if self.mode != "MANUAL" or self.active_motion is None:
            return
        kind, value = self.active_motion
        pwm = self.pwm_slider.value()
        wheel_radius_m = self.vehicle_fields["wheel_radius_mm"].value() / 1000.0
        max_speed = rpm_to_mps(self.vehicle_fields["max_rpm"].value(), wheel_radius_m)
        if kind == "move":
            vx, vy = angle_pwm_to_twist(value, pwm, max_speed)
            self.ros.send_twist(vx, vy, 0.0)
        elif kind == "rotate":
            scale = pwm / 255.0
            half_span = (
                self.vehicle_fields["wheelbase_mm"].value()
                + self.vehicle_fields["track_width_mm"].value()
            ) / 2000.0
            max_wz = max_speed / max(half_span, 1e-6)
            self.ros.send_twist(0.0, 0.0, value * max_wz * scale)
        elif kind == "twist":
            vx, vy, wz = value
            now = time.monotonic()
            dt = max(0.001, min(0.10, now - self.ik_last_update))
            self.ik_last_update = now
            fields = self.vehicle_fields
            self.ik_limited_twist = mass_limited_twist(
                (vx, vy, wz), self.ik_limited_twist, dt,
                fields["mass_kg"].value(),
                fields["chassis_length_mm"].value() / 1000.0,
                fields["chassis_width_mm"].value() / 1000.0,
                fields["wheelbase_mm"].value() / 1000.0,
                fields["track_width_mm"].value() / 1000.0,
                fields["wheel_radius_mm"].value() / 1000.0,
                fields["motor_torque_kgcm"].value(),
                fields["ik_torque_utilization"].value(),
                fields["max_rpm"].value(),
            )
            self.ros.send_twist(*self.ik_limited_twist)

    def stop_motion(self) -> None:
        self.ik_auto_stop_timer.stop()
        self.motion_timer.stop()
        self.active_motion = None
        self.ik_limited_twist = (0.0, 0.0, 0.0)
        self.ros.send_twist(0.0, 0.0, 0.0)

    def eventFilter(self, watched, event):
        key_names = {
            Qt.Key_Up: "up", Qt.Key_Down: "down",
            Qt.Key_Left: "left", Qt.Key_Right: "right",
        }
        if event.type() not in (QEvent.KeyPress, QEvent.KeyRelease) or event.key() not in key_names:
            return super().eventFilter(watched, event)
        # Đang gõ trong ô nhập (chat AI, ô số…) ⇒ phím mũi tên dùng để di con trỏ, KHÔNG lái xe.
        focus = QApplication.focusWidget()
        if isinstance(focus, (QLineEdit, QTextEdit, QPlainTextEdit, QAbstractSpinBox)) or (
                isinstance(focus, QComboBox) and focus.isEditable()):
            return super().eventFilter(watched, event)
        name = key_names[event.key()]
        if self.mode != "MANUAL":
            if event.type() == QEvent.KeyPress:
                self.statusBar().showMessage(
                    "Phím điều khiển đang khóa; hãy chọn chế độ ĐIỀU KHIỂN trước.", 4000
                )
            return True
        if event.isAutoRepeat():
            return True
        if event.type() == QEvent.KeyPress:
            self.pressed_directions.add(name)
        else:
            self.pressed_directions.discard(name)
        angle = keyboard_motion_angle(self.pressed_directions)
        if angle is None:
            self.stop_motion()
        else:
            self.active_motion = ("move", angle)
            self.repeat_motion()
            self.motion_timer.start()
        return True

    def vehicle_values_si(self) -> dict:
        f = self.vehicle_fields
        return {
            "mass_kg": f["mass_kg"].value(), "motor_torque_kgcm": f["motor_torque_kgcm"].value(),
            "ik_torque_utilization": f["ik_torque_utilization"].value(), "wheel_diameter_m": f["wheel_diameter_mm"].value() / 1000.0,
            "chassis_length_m": f["chassis_length_mm"].value() / 1000.0, "chassis_width_m": f["chassis_width_mm"].value() / 1000.0,
            "wheelbase_m": f["wheelbase_mm"].value() / 1000.0, "track_width_m": f["track_width_mm"].value() / 1000.0,
            "encoder_ppr_motor": f["encoder_ppr"].value(), "gear_ratio": f["gear_ratio"].value(),
            "max_motor_rpm": f["max_rpm"].value(),
        }

    def refresh_vehicle_usage(self) -> None:
        """ADR-044: cho người dùng thấy thông số đang chảy vào đâu + các đại lượng suy ra."""
        from . import vehicle_store
        d = vehicle_store.derived(self.vehicle_values_si())
        self.vehicle_usage.setText(
            f"Đang dùng ở: odometry + động học bánh (controller, ngay khi Áp dụng) ✓ · ESP32/STM32 ✓ · Nav2 (footprint "
            f"±{d['half_length_m']:.3f}×±{d['half_width_m']:.3f} m, tiến {d['max_wheel_speed_mps']:.3f} m/s, ngang "
            f"{d['max_lateral_speed_mps']:.3f} m/s, quay {d['max_rotation_radps']:.2f} rad/s, gia tốc ≤ {d['max_accel_mps2']:.2f} m/s² — "
            "áp dụng lần bật Nav2 sau) ✓ · Trợ lý AI (tốc độ bánh, sải xe, thân xe — lần mở app sau) ✓. "
            f"Lưu ở {vehicle_store.store_path()}.")

    def apply_vehicle(self) -> None:
        from . import vehicle_store
        f = self.vehicle_fields
        if not vehicle_store.save(self.vehicle_values_si()):
            self.statusBar().showMessage("Không lưu được vehicle.yaml — chỉ áp dụng trong phiên này.", 7000)
        command = "VEH,{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}".format(
            f["wheel_diameter_mm"].value(), f["wheelbase_mm"].value(),
            f["track_width_mm"].value(), f["encoder_ppr"].value(),
            f["gear_ratio"].value(), f["max_rpm"].value())
        self.ros.send_command("both", command)
        self.update_manual_pwm_label(self.pwm_slider.value())
        self.update_inverse_kinematics_preview()
        self.refresh_vehicle_usage()
        self.statusBar().showMessage("Đã áp dụng + lưu thông số xe: odometry dùng ngay; Nav2 lần bật sau; AI lần mở app sau.", 8000)

    def apply_pid(self) -> None:
        command = "PID,{:.5f},{:.5f},{:.5f}".format(
            self.pid_fields["kp"].value(), self.pid_fields["ki"].value(),
            self.pid_fields["kd"].value())
        self.ros.send_command("stm32", command)
        trim = self.trim_field.value()
        self.ros.send_command("stm32", f"TRIM,{trim},{trim},{trim},{trim}")
        self.ros.send_command(
            "stm32",
            f"CCC,{1 if self.ccc_enabled.isChecked() else 0},{self.ccc_gain.value():.3f}",
        )
        self.ros.send_command("stm32", f"PIDEN,{1 if self.pid_enabled.isChecked() else 0}")
        self.statusBar().showMessage(
            "Đã áp dụng PID toàn xe và cấu hình CCC; CCC chỉ hoạt động khi PID bật và encoder feedback còn mới.",
            6000,
        )

    def mark_wheel_pid_dirty(self, _value=None) -> None:
        """Stop mirroring firmware telemetry once the user edits a field."""
        self.wheel_pid_dirty = True

    def save_wheel_pid(self) -> None:
        """Send one PIDW,<wheel>,kp,ki,kd command per wheel to the STM32."""
        for wheel in WHEELS:
            fields = self.wheel_pid_fields[wheel]
            self.ros.send_command(
                "stm32",
                wheel_pid_command(
                    wheel,
                    fields["kp"].value(),
                    fields["ki"].value(),
                    fields["kd"].value(),
                ),
            )
        self.statusBar().showMessage(
            "Đã lưu PID riêng cho từng bánh (FL, FR, RL, RR) qua PIDW.", 6000
        )

    def read_wheel_pid(self) -> None:
        """Re-arm telemetry mirroring and ask the STM32 for its current PID."""
        self.wheel_pid_dirty = False
        self.ros.send_command("stm32", "GETCFG")
        self.statusBar().showMessage("Đang đọc PID hiện tại của 4 bánh từ STM32…", 5000)

    def apply_sensors(self) -> None:
        for name, fields in self.sensor_fields.items():
            if fields[0].value() <= fields[1].value():
                QMessageBox.warning(
                    self,
                    "Ngưỡng không hợp lệ",
                    f"{name}: khoảng bắt đầu phanh phải lớn hơn khoảng dừng hẳn.",
                )
                return
        if not self.servo_right.value() < self.servo_center.value() < self.servo_left.value():
            QMessageBox.warning(
                self,
                "Góc servo không hợp lệ",
                "Cần thỏa mãn: góc phải < góc giữa < góc trái (ví dụ 10 < 90 < 170).",
            )
            return
        if self.auto_min_pwm.value() > self.auto_pwm.value():
            QMessageBox.warning(
                self,
                "PWM không hợp lệ",
                "PWM tối thiểu không được lớn hơn PWM tự hành.",
            )
            return
        for name, fields in self.sensor_fields.items():
            self.ros.send_command("esp32", f"SENSOR,{name},{fields[0].value():g},{fields[1].value():g}")
        self.ros.send_command("esp32", f"AUTO_PWM,{self.auto_pwm.value()}")
        self.ros.send_command("esp32", f"AUTO_MIN,{self.auto_min_pwm.value()}")
        self.ros.send_command("controller", f"AUTO_REVERSE_PWM,{self.auto_reverse_pwm.value()}")
        self.ros.send_command("controller", f"AUTO_REVERSE_TIME,{self.auto_reverse_time.value():g}")
        self.ros.send_command(
            "esp32", f"SERVO,{self.servo_left.value()},{self.servo_center.value()},{self.servo_right.value()}"
        )

    def update_gateway(self, data: dict) -> None:
        self.latest_gateway_status = dict(data)
        if self._launch_alive("slam"):
            try:
                gap_count = int(data.get("encoder_motion_gap_count", 0))
            except (TypeError, ValueError):
                gap_count = 0
            if gap_count > self.slam_encoder_gap_count_baseline:
                self.slam_odometry_degraded = True
        # An open serial handle is not proof that telemetry is arriving. In
        # particular, None must stay offline rather than being coerced to 0.
        esp_ok = serial_link_is_fresh(data, "esp32")
        stm_ok = serial_link_is_fresh(data, "stm32")
        self.set_connection_label(self.esp_status, "ESP32", esp_ok)
        self.set_connection_label(self.stm_status, "STM32", stm_ok)
        # The ESP32/STM32 links come straight off the Pi; they can be ONLINE
        # while the control core on machine 1 is down. Say so explicitly, else
        # the buttons look broken for no visible reason.
        core_ok = bool(data.get("controller_alive"))
        self.set_connection_label(self.core_status, "LÕI ROBOT", core_ok)
        imu_age = data.get("imu_age_s")
        if hasattr(self, "imu_status") and imu_age is not None:
            # 0.5 s is too tight for a 50 Hz stream that travels over the
            # Wi-Fi/SSH tunnel: one short burst gap made the label blink even
            # though the IMU was healthy.  2 s still catches a real failure.
            self.set_imu_connection(float(imu_age) < 2.0)
        self.update_motion_status(data)
        self.update_correction_status(data)
        self.update_calibration_status(data)
        message = (
            f"ESP32 age={data.get('esp32_age_s')} s | STM32 age={data.get('stm32_age_s')} s"
        )
        if data.get("esp32_port_open") and not esp_ok:
            message += (
                " | Cổng USB ESP32 đang mở nhưng chưa có telemetry hợp lệ gần đây"
                f" (FW={data.get('esp32_fw') or 'chưa nhận'}; UART age={data.get('esp32_uart_age_s')} s)"
            )
        if self._launch_alive("slam") and (
            data.get("encoder_odometry_stale") or not data.get("encoder_timing_valid", True)
        ):
            message += " | Đang chờ telemetry encoder hồi phục trước khi lưu map"
        elif self._launch_alive("slam") and self.slam_odometry_degraded:
            message += " | Mất odometry khi robot đang chạy trong phiên này — cần lập lại map"
        if not core_ok:
            message += " | Chưa thấy lõi robot trên máy 1 (app2.py) — lệnh chưa tới robot"
        controller_mode = str(data.get("mode", "")).upper()
        if core_ok and controller_mode and controller_mode != self.mode:
            now = time.monotonic()
            if now - self.last_mode_reassert_at >= 0.5:
                # Publish to both so the laptop arbitration gate and the
                # downstream MCU protocol return to the same safe owner. This
                # also covers controller respawn, where the original MODE
                # message may have been sent while no subscriber existed.
                self.ros.send_command("both", f"MODE,{self.mode}")
                self.last_mode_reassert_at = now
            message += (
                f" | LỆCH MODE: dashboard={self.mode}, controller={controller_mode}; "
                "đang đồng bộ lại quyền điều khiển"
            )
        target_rpm = data.get("target_wheel_rpm")
        if core_ok and self.mode == "MANUAL" and isinstance(target_rpm, list):
            if not any(abs(float(value)) >= 1.0 for value in target_rpm):
                message += " | Controller chưa nhận vận tốc khác 0 từ tay cầm"
        self.statusBar().showMessage(message)

    def update_motion_status(self, data: dict) -> None:
        """Show whether the robot is really moving or only spinning its wheels."""
        if not hasattr(self, "motion_status"):
            return
        state = str(data.get("motion_state", "idle"))
        if state == "slip":
            text, color = "TRƯỢT/KÊ BÁNH — ĐÃ CHẶN ODOM", "#b71c1c"
        elif state == "moving":
            text, color = "ĐANG DI CHUYỂN THẬT", "#1b5e20"
        else:
            text, color = "ĐỨNG YÊN", "#37474f"
        self.motion_status.setText(text)
        self._apply_status_style(
            self.motion_status,
            color,
            f"font-weight:700; padding:5px; background:{color}; border-radius:4px; color:white",
        )

    def update_correction_status(self, data: dict) -> None:
        """Summarise the two automatic correction loops for the operator."""
        if not hasattr(self, "correction_status"):
            return
        if "wheel_trim" not in data and "heading_hold_engaged" not in data:
            # Machine 1's controller is offline; the Pi-only view has nothing
            # about these laptop-side loops.
            self.correction_status.setText("Chưa thấy lõi robot trên máy 1 — trạng thái hiệu chỉnh không khả dụng")
            return
        relay = "Pi (trễ ~2 ms)" if data.get("rpm_feedback_relay") == "pi_local" else "laptop qua Wi-Fi (trễ ~50-100 ms)"
        closed = "BẬT" if data.get("pid_enabled") else "TẮT"
        auto = " (tự động)" if data.get("closed_loop_auto") else ""
        hold = "ANG" if data.get("heading_hold_engaged") else "thả"
        trim = data.get("wheel_trim") or [0, 0, 0, 0]
        relative = data.get("wheel_trim_relative_error") or [0.0, 0.0, 0.0, 0.0]
        lines = (
            f"Feedback encoder qua: {relay}\n"
            f"PID/CCC toàn xe: {closed}{auto}\n"
            f"Heading-hold IMU: {hold} (target {data.get('heading_hold_target_deg')}°, yaw {data.get('imu_yaw_deg')}°)\n"
            "Trim FL/FR/RL/RR: "
            + "/".join(f"{int(value):+d}" for value in trim)
            + "  (lệch tương đối "
            + "/".join(f"{float(value):+.1%}" for value in relative)
            + ")"
        )
        self.correction_status.setText(lines)

    def set_motion_guard(self, checked: bool) -> None:
        self.ros.send_command("controller", f"MOTIONGUARD,{1 if checked else 0}")
        self.statusBar().showMessage(
            "Đã " + ("BẬT" if checked else "TẮT")
            + " chặn odometry khi bánh quay tại chỗ.", 4000
        )

    MODE_NAMES = {"MANUAL": "ĐIỀU KHIỂN", "MIT": "MIT", "AUTO": "TỰ HÀNH", "NAV": "NAV2", "NL": "AI", "STOP": "DỪNG"}

    def _highlight_mode(self, mode: str) -> None:
        """ADR-043: chỉ nút của chế độ đang chạy mang màu nhấn; ô MODE nền nhạt (STOP = xám chờ)."""
        for key, button in getattr(self, "mode_buttons", {}).items():
            if button.property("role") != ("primary" if key == mode else "secondary"):
                set_role(button, "primary" if key == mode else "secondary")
        if hasattr(self, "mode_status"):
            kind = "idle" if mode == "STOP" else "info"
            self.mode_status.setText(f"●  CHẾ ĐỘ: {self.MODE_NAMES.get(mode, mode)}")
            self._apply_status_style(self.mode_status, kind, ui_theme.status_qss(kind, "5px 8px"))

    def _apply_status_style(self, label: QLabel, color: str, style: str) -> None:
        """Apply a stylesheet only when the colour actually changes.

        Every setStyleSheet() call re-parses the sheet, re-resolves style and
        repaints the widget.  At 5-10 Hz across many labels that floods the Qt
        main loop and freezes the UI.  Status colours only change on
        online/offline or threshold crossings, so cache the last value and skip
        the repaint when nothing changed.
        """
        if label.property("status_color") != color:
            label.setProperty("status_color", color)
            label.setStyleSheet(style)

    def set_connection_label(self, label: QLabel, name: str, connected: bool) -> None:
        label.setText(f"●  {name}: {'ONLINE' if connected else 'OFFLINE'}")
        kind = "ok" if connected else "alarm"
        self._apply_status_style(label, kind, ui_theme.status_qss(kind, "7px 10px"))

    def update_esp32(self, data: dict) -> None:
        if not self.encoder_cpr_dirty and isinstance(data.get("encoder_cpr"), list):
            try:
                self.set_encoder_cpr_fields(data["encoder_cpr"])
            except ValueError:
                pass
        names = ("FRONT", "LEFT", "RIGHT", "REAR")
        for index, value in enumerate(data.get("sensor_cm", [None] * 4)):
            if index < len(self.sensor_labels):
                label = self.sensor_labels[index]
                label.setText("-- cm" if value is None else f"{float(value):.1f} cm")
                if value is None:
                    color = "#616161"
                else:
                    brake, stop = self.sensor_fields[names[index]]
                    color = "#b71c1c" if float(value) <= stop.value() else ("#e65100" if float(value) < brake.value() else "#1b5e20")
                self._apply_status_style(
                    label,
                    color,
                    f"font-size:20px; font-weight:700; padding:4px; background:{color}; color:white; border-radius:4px",
                )
        auto = data.get("auto", {})
        self.auto_reason.setText(
            f"AUTO: {auto.get('reason', '--')} | góc {auto.get('angle', 0)}° | PWM {auto.get('pwm', 0)}"
        )
        vectors = {
            1: data.get("encoder_count", []), 2: data.get("wheel_deg", []),
            3: data.get("wheel_m", []), 4: data.get("rpm", []),
        }
        for column, values in vectors.items():
            for row, value in enumerate(values[:4]):
                text = f"{value:.4f}" if isinstance(value, float) else str(value)
                self.wheel_table.item(row, column).setText(text)

    def update_stm32(self, data: dict) -> None:
        raw_safety = data.get("safety_stop")
        if raw_safety is not None:
            try:
                self.latest_stm_safety_stop = bool(int(raw_safety))
            except (TypeError, ValueError, OverflowError):
                pass
        for column, key in ((5, "target_rpm"), (6, "pwm")):
            for row, value in enumerate(data.get(key, [])[:4]):
                text = f"{value:.2f}" if isinstance(value, float) else str(value)
                self.wheel_table.item(row, column).setText(text)
        self.update_calibration_readout(data)
        # Mirror the firmware's per-wheel PID until the user edits a field.
        if not self.wheel_pid_dirty:
            parsed = parse_wheel_pid(data)
            if parsed:
                for wheel, (kp, ki, kd) in parsed.items():
                    fields = self.wheel_pid_fields.get(wheel)
                    if not fields:
                        continue
                    for field, value in ((fields["kp"], kp), (fields["ki"], ki), (fields["kd"], kd)):
                        field.blockSignals(True)
                        field.setValue(value)
                        field.blockSignals(False)

    def update_calibration_readout(self, data: dict) -> None:
        """Mirror encoder thực đo (và độ lệch) vào tab Hiệu chuẩn bánh."""
        if not self.cal_rpm_labels:
            return
        wheels = ("FL", "FR", "RL", "RR")
        measured = data.get("rpm", [])[:4]
        for index, wheel in enumerate(wheels):
            value = measured[index] if index < len(measured) else None
            meas_label = self.cal_rpm_labels.get(f"meas_{wheel}")
            pwm_label = self.cal_rpm_labels.get(f"pwm_{wheel}")
            err_label = self.cal_rpm_labels.get(f"err_{wheel}")
            if isinstance(value, (int, float)) and math.isfinite(value):
                if meas_label is not None:
                    meas_label.setText(f"{value:.1f}")
                if pwm_label is not None:
                    pwm_label.setText(f"{value:.1f}")
                if err_label is not None and wheel in self.cal_rpm_targets:
                    error = self.cal_rpm_targets[wheel].value() - float(value)
                    err_label.setText(f"{error:+.1f}")
            else:
                if meas_label is not None:
                    meas_label.setText("--")
                if pwm_label is not None:
                    pwm_label.setText("--")
                if err_label is not None:
                    err_label.setText("--")

    def update_calibration_status(self, data: dict) -> None:
        """Refresh the calibration tab's status line from merged gateway status."""
        if not hasattr(self, "cal_status"):
            return
        if not self.cal_pwm_active and not self.cal_speed_active:
            self.cal_status.setText(
                "Trạng thái: đang ở chế độ điều khiển bình thường. "
                "Bật Manual PWM hoặc Speed Control để hiệu chỉnh."
            )
            return
        mode = "Manual PWM (bỏ qua vòng kín)" if self.cal_pwm_active else "Speed Control (đóng vòng PID/CCC)"
        relay = data.get("rpm_feedback_relay", "?")
        relay_text = {
            "pi_local": "Pi cục bộ (~2 ms)",
            "laptop_wifi": "laptop qua Wi-Fi (~50–100 ms)",
        }.get(relay, str(relay))
        closed = "BẬT" if data.get("pid_enabled") else "TẮT"
        trim = data.get("wheel_trim") or [0, 0, 0, 0]
        lines = (
            f"Đang hiệu chỉnh: {mode}\n"
            f"Feedback encoder: {relay_text}   Vòng kín (PID/CCC): {closed}\n"
            "Trim FL/FR/RL/RR: " + "/".join(f"{int(v):+d}" for v in trim)
        )
        self.cal_status.setText(lines)

    def update_camera(self, image: QImage) -> None:
        if image.isNull():
            return
        self.camera_label.setImage(image)

    def _refresh_camera_frame(self) -> None:
        if self.camera_stream is None:
            return
        image = self.camera_stream.take_latest_frame()
        if image is not None:
            self.update_camera(image)          # chấm LiDAR (nếu bật) do CameraView vẽ chồng lên khung mới

    def _on_fusion_toggled(self, enabled: bool) -> None:
        if hasattr(self, "fusion_worker"):
            if enabled:
                self.fusion_worker.enabled_event.set()
            else:
                self.fusion_worker.enabled_event.clear()
        self._fusion_overlay_image = None
        self.camera_label.setOverlayPoints([])
        self._fusion_status_mono = 0.0
        if hasattr(self, "fusion_status_label"):
            self.fusion_status_label.setText("Đang chờ calibration và cảm biến" if enabled else "FUSION_OFF")

    def update_fusion_overlay(self, image: QImage, status: dict) -> None:
        state = status.get("status", "UNKNOWN")
        if "dots" in status and self.fusion_checkbox.isChecked():
            self.camera_label.setOverlayPoints(status["dots"], status.get("image_size", (640, 480)))
        # Nhãn trạng thái đổi chữ tối đa 2 lần/s (trừ khi đổi trạng thái) — đổi liên tục từng làm layout nhảy.
        now = time.monotonic()
        if state == getattr(self, "_fusion_status_state", None) and now - getattr(self, "_fusion_status_mono", 0.0) < 0.5:
            return
        self._fusion_status_state, self._fusion_status_mono = state, now
        delta = status.get("delta_s")
        detail = status.get("detail")
        parts = [state]
        if "points" in status:
            parts.append(f"điểm={status['points']}")
        if "processing_fps" in status:
            parts.append(f"fusion={float(status['processing_fps']):.1f} Hz")
        if delta is not None:
            parts.append(f"Δt={float(delta) * 1000:+.0f} ms (ước lượng theo lúc nhận frame)")
        if detail:
            parts.append(str(detail))
        self.fusion_status_label.setText(" · ".join(parts))

    # Camera <-> LiDAR calibration is measured offline (ADR-014) and stored in
    # ~/.config/mecanum_robot; the dashboard only displays the overlay.
    def _laser_in_base(self):
        try:
            return self.ros.laser_in_base_matrix()
        except Exception:  # TF not received yet: fall back to the URDF constants
            return None

    def recheck_camera_health(self) -> None:
        """Non-blocking probe of the NAT gateway camera port (portproxy check)."""
        self.camera_status_label.setText("Đang kiểm tra gateway camera…")
        probe = CameraHealthProbe(self)
        probe.result_ready.connect(self.update_camera_status)
        probe.finished.connect(probe.deleteLater)
        self._camera_health_probe = probe
        probe.start()

    def connect_camera_stream(self) -> None:
        """Read the camera from the Wi-Fi media endpoint, never from DDS."""
        url = self.camera_url_edit.text().strip()
        if self.camera_stream is not None:
            old_stream = self.camera_stream
            old_stream.requestInterruption()
            if not old_stream.wait(3500):
                self.camera_status_label.setText("Đang chờ đóng kết nối camera cũ…")
                return
            self.camera_stream = None
            old_stream.deleteLater()
        self.camera_label.clear()
        self.camera_label.setText("Đang kết nối camera…")
        self.camera_status_label.setText(f"Đang mở {url}")
        stream = HttpMjpegCamera(url, self)
        stream.status_changed.connect(self.update_camera_status)
        self.camera_stream = stream
        stream.start()

    def update_camera_status(self, message: str, connected: bool) -> None:
        color = "#1b5e20" if connected else "#8b0000"
        self._apply_status_style(self.camera_status_label, color, f"color:{color}; font-weight:600")
        self.camera_status_label.setText(message)
        if not connected:
            self.camera_label.clear()
            self.camera_label.setText(message)

    def update_pose(self, pose: dict) -> None:
        if pose.get("frame_id") == "map":
            self.map_pose_received = True
            self.map_pose_last_received = time.monotonic()
            self.latest_map_pose = (pose["x"], pose["y"], pose["theta"])
        # Ignore odom-only samples here. A short TF cache/discovery gap must
        # not erase a map pose that AMCL has already supplied on /amcl_pose.
        self._refresh_normalized_map_visibility()

    def _has_fresh_map_pose(self, max_age: float = 3.0) -> bool:
        return bool(
            self.map_pose_received
            and self.latest_map_pose is not None
            and time.monotonic() - self.map_pose_last_received < max_age
        )

    def _has_fresh_nav_scan(self, max_age: float = 0.75) -> bool:
        """Require a scan that passed the controller's exact-time odom TF gate."""
        value = (self.latest_gateway_status or {}).get("slam_scan_age_s")
        try:
            age = float(value)
        except (TypeError, ValueError):
            return False
        return math.isfinite(age) and 0.0 <= age < max_age

    def _nav_scan_diagnostic(self) -> str:
        status = self.latest_gateway_status or {}
        raw_age = status.get("lidar_age_s")
        local_age = status.get("slam_scan_age_s")
        return (
            "Nav2 cần scan LiDAR mới đã qua kiểm tra TF odom→laser. "
            f"Scan đầu vào age={raw_age}s; scan dùng cho Nav2 age={local_age}s. "
            "Nếu scan đầu vào còn mới nhưng scan Nav2 bị cũ, kiểm tra TF odom→laser; "
            "nếu cả hai bị cũ, kiểm tra LiDAR/DDS/gateway."
        )

    def update_nav2_ready(self, ready: bool) -> None:
        self.nav2_action_ready = bool(ready)
        self._refresh_normalized_map_visibility()
        self._refresh_motion_test_status()

    def _update_map_selection_status(self) -> None:
        label = getattr(self, "map_selection_status", None)
        combo = getattr(self, "map_combo", None)
        if label is None or combo is None:
            return
        data = combo.currentData()
        if not data:
            label.setText("Chưa chọn bản đồ.")
            return
        path = Path(str(data))
        try:
            data_yaml = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            res = float(data_yaml.get("resolution", 0.0))
        except Exception:
            res = 0.0
        label.setText(f"Đang dùng: {path.name} ({res:.4f} m/ô) — tên hiển thị: {combo.currentText()}.")

    def _refresh_normalized_map_visibility(self) -> None:
        """Show the selected normalized map as soon as AMCL loads that map.

        Point editing is independent of Nav2 startup and costmap subscriptions;
        only sending a navigation goal requires the Nav2 action server.
        """
        if not hasattr(self, "route_map_view"):
            return
        self._update_map_selection_status()
        selected = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        localization_map = getattr(self, "localization_map", None)
        amcl_on = bool(self._launch_alive("localization") and localization_map)
        selected_ok = bool(selected) and Path(str(selected)).is_file()
        # Hiện bản đồ ngay khi đã CHỌN (không chờ AMCL/Nav2) ⇒ đặt/lưu điểm trước, bật Nav2 sau.
        self.route_map_view.setVisible(selected_ok)
        if not selected_ok:
            self.route_map_view.robot_pose = None
            self.route_map_view.global_costmap = None
            self.route_map_view.global_plan = []
            self.normalized_map_status.setText("Chọn bản đồ để hiện bản đồ và đặt/lưu điểm đến.")
            return
        loaded_path = getattr(self.route_map_view, "map_path", None)
        if loaded_path is None or Path(loaded_path).resolve() != Path(str(selected)).resolve():
            self.load_overview_map(str(selected))
        same_as_amcl = amcl_on and Path(str(localization_map)).resolve() == Path(str(selected)).resolve()
        if not same_as_amcl:
            # Vị trí robot / costmap / lộ trình chỉ có nghĩa khi AMCL chạy ĐÚNG bản đồ này.
            self.route_map_view.robot_pose = None
            self.route_map_view.global_costmap = None
            self.route_map_view.global_plan = []
            self.normalized_map_status.setText(
                "AMCL đang chạy bản đồ khác — bấm Bật Nav2 để nạp lại bản đồ đang chọn. Vẫn đặt/lưu điểm được."
                if amcl_on else
                "Đặt/lưu điểm được ngay; bấm Bật Nav2 (tự bật AMCL) khi sẵn sàng."
            )
            self._apply_costmap_view(str(selected))
            self.route_map_view.update()
            return
        pose_is_fresh = self._has_fresh_map_pose()
        self.route_map_view.robot_pose = self.latest_map_pose if pose_is_fresh else None
        nav_ready = self._launch_alive("navigation") and self.nav2_action_ready
        if not nav_ready:
            # Do not leave a stale overlay from a previous Nav2 session over
            # the map while the operator is preparing named destinations.
            self.route_map_view.global_costmap = None
            self.route_map_view.global_plan = []
        self._apply_costmap_view(str(selected))
        costmap = self.route_map_view.global_costmap if nav_ready else None
        if nav_ready and costmap:
            lethal = self._lethal_cells(costmap)
            self.normalized_map_status.setText(
                f"AMCL: {'đã định vị' if pose_is_fresh else 'đang chờ pose'} | Nav2: sẵn sàng "
                f"| Global costmap: {costmap['width']}×{costmap['height']} "
                f"@ {costmap['resolution']:.3f} m/ô | ô vật cản: {lethal} | Frame: map"
            )
        elif nav_ready:
            self.normalized_map_status.setText(
                "Bản đồ sẵn sàng đánh dấu | AMCL: "
                f"{'đã định vị' if pose_is_fresh else 'đang chờ pose'} "
                "| Nav2: sẵn sàng | đang chờ costmap…"
            )
        else:
            self.normalized_map_status.setText(
                "Bản đồ sẵn sàng đánh dấu/lưu điểm | AMCL: "
                f"{'đã định vị' if pose_is_fresh else 'đang chờ pose'} "
                "| Nav2 chưa bật; điểm chỉ được lưu, chưa gửi goal."
            )
        self.route_map_view.update()

    def _costmap_view_on(self) -> bool:
        button = getattr(self, "costmap_view_button", None)
        return button is None or button.isChecked()

    def _preview_costmap_dict(self, map_path: str) -> Optional[dict]:
        """Costmap XEM TRƯỚC (chưa có Nav2) từ bản đồ + thông số costmap đã lưu của map ⇒ dict giống ``/global_costmap/costmap``."""
        key = (str(map_path), Path(map_path).stat().st_mtime if Path(map_path).is_file() else 0)
        cached = getattr(self, "_costmap_preview_cache", None)
        if cached and cached[0] == key:
            return cached[1]
        try:
            from dataclasses import replace
            from .costmap_preview import build_cost_grid, load_costmap_params
            from .costmap_texture import _cost_to_level
            from .map_cleanup import classes_from_gray
            from .nav2_virtual import preferred_costmap_profile_path
            meta = yaml.safe_load(Path(map_path).read_text(encoding="utf-8")) or {}
            image = Path(str(meta["image"]))
            image = image if image.is_absolute() else Path(map_path).parent / image
            gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                return None
            classes = classes_from_gray(gray, float(meta.get("free_thresh", 0.196)), float(meta.get("occupied_thresh", 0.65)),
                                        bool(int(meta.get("negate", 0))))
            params = load_costmap_params()
            profile_path = preferred_costmap_profile_path(map_path)
            if profile_path.is_file():
                prof = yaml.safe_load(profile_path.read_text(encoding="utf-8")) or {}
                static = (prof.get("static") or {}) if isinstance(prof, dict) else {}
                if static.get("inflation_radius_m") is not None and static.get("cost_scaling_factor") is not None:
                    params = replace(params, inflation_radius_m=float(static["inflation_radius_m"]),
                                     cost_scaling_factor=float(static["cost_scaling_factor"]))
            res = float(meta.get("resolution", 0.05))
            origin = [float(v) for v in (meta.get("origin") or [0, 0, 0])][:3]
            cost, _ = build_cost_grid(classes, res, (), params, origin=origin)
            cost = np.asarray(cost)
            levels = np.where(cost >= 255, -1, _cost_to_level(np.clip(cost, 0, 254)))
            levels = np.flipud(levels)                             # ảnh (hàng 0 = trên) ⇒ OccupancyGrid (hàng 0 = dưới)
            grid = {"frame_id": "map", "width": int(levels.shape[1]), "height": int(levels.shape[0]), "resolution": res,
                    "origin": (origin[0], origin[1], origin[2] if len(origin) > 2 else 0.0),
                    "data": tuple(int(v) for v in levels.reshape(-1)), "preview": True}
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            self.statusBar().showMessage(f"Không dựng được costmap xem trước: {exc}", 6000)
            return None
        self._costmap_preview_cache = (key, grid)
        return grid

    def _apply_costmap_view(self, map_path: Optional[str]) -> None:
        """Nút "Xem costmap": bật ⇒ costmap xem trước khi chưa có costmap thật; tắt ⇒ ẩn lớp costmap."""
        view = self.route_map_view
        if not self._costmap_view_on():
            view.global_costmap = None
            return
        real = view.global_costmap if view.global_costmap and not view.global_costmap.get("preview") else None
        if real is None and map_path:
            view.global_costmap = self._preview_costmap_dict(map_path)

    def _cost_level_at(self, x: float, y: float) -> Optional[int]:
        grid = getattr(getattr(self, "route_map_view", None), "global_costmap", None)
        if not grid:
            return None
        ox, oy = grid["origin"][0], grid["origin"][1]
        col = int((x - ox) / grid["resolution"])
        row = int((y - oy) / grid["resolution"])
        if not (0 <= col < grid["width"] and 0 <= row < grid["height"]):
            return None
        return int(grid["data"][row * grid["width"] + col])

    def _lethal_cells(self, costmap: dict) -> int:
        """Số ô vật cản (≥ 99) — tính một lần cho mỗi costmap mới (ADR-021), không lặp lại ~11 Hz."""
        key = costmap["data"]
        cached = getattr(self, "_lethal_cache", None)
        if cached is None or cached[0] is not key:
            cached = (key, int(np.count_nonzero(np.asarray(costmap["data"], dtype=np.int16) >= 99)))
            self._lethal_cache = cached
        return cached[1]

    def update_global_costmap(self, grid: dict) -> None:
        if not hasattr(self, "route_map_view") or grid.get("frame_id") != "map":
            return
        if not self._costmap_view_on():
            return
        self.route_map_view.global_costmap = grid
        self.route_map_view.update()

    def update_global_plan(self, points) -> None:
        if not hasattr(self, "route_map_view"):
            return
        self.route_map_view.global_plan = list(points or [])
        if self.route_map_view.global_plan:
            endpoint = self.route_map_view.global_plan[-1]
            self.route_map_view.selected_goal = endpoint
            history = self.route_map_view.goal_history
            if not history or math.dist(endpoint, history[-1][:2]) >= 0.20:
                history.append((endpoint[0], endpoint[1], 0.0))
                self.route_map_view.goal_history = history[-20:]
        self.route_map_view.update()

    def reset_encoder_counters(self) -> None:
        reply = QMessageBox.question(
            self,
            "Reset encoder",
            "Đặt lại bộ đếm encoder của cả 4 động cơ về 0?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self.ros.send_command("both", "RESETENC")
            self.statusBar().showMessage(
                "Đã gửi RESETENC tới ESP32 — encoder count/deg/m của 4 bánh đặt về 0.", 5000
            )

    def set_imu_connection(self, connected: bool) -> None:
        self.imu_status.setText("ONLINE" if connected else "OFFLINE")
        color = "#1b5e20" if connected else "#5d1f1f"
        self._apply_status_style(
            self.imu_status,
            color,
            f"font-weight:700; padding:5px; background:{color}; color:white; border-radius:4px",
        )

    def update_imu(self, data: dict) -> None:
        self.set_imu_connection(True)
        self.imu_rate.setText(f"{float(data.get('rate_hz', 0.0)):.1f} Hz")
        self.imu_accel.setText(
            "X trước {ax:+.2f}   Y trái {ay:+.2f}   Z lên {az:+.2f} m/s²".format(**data)
        )
        radians_to_degrees = 180.0 / 3.141592653589793
        self.imu_gyro.setText(
            "X trước {:+.2f}   Y trái {:+.2f}   Z lên {:+.2f} °/s".format(
                data["gx"] * radians_to_degrees,
                data["gy"] * radians_to_degrees,
                data["gz"] * radians_to_degrees,
            )
        )
        self.imu_tilt.setText(
            f"Roll {float(data['roll_deg']):+.1f}°   Pitch {float(data['pitch_deg']):+.1f}°"
        )
        temperature = data.get("temperature_c")
        self.imu_temperature.setText("-- °C" if temperature is None else f"{float(temperature):.1f} °C")

    def reset_pose_origin(self) -> None:
        from std_msgs.msg import String
        msg = String()
        msg.data = "RESET"
        self.ros.reset_pub.publish(msg)
        # The controller's reset only clears the encoder-delta baseline; the
        # fused odom pose lives inside the EKF. Snap it back to the origin for
        # RViz's odom frame after a reposition.
        self.ros.reset_ekf_pose()
        self.statusBar().showMessage("Đã reset odom + EKF về gốc tọa độ.", 4000)

    # ------------------------------------------------------------------
    # Mapping / localisation / navigation tab
    # ------------------------------------------------------------------
    # ---- Bản đồ 3D (ADR-017): chỉ khi MECANUM_CAMERA_3D=1 và đã cài octomap_server ----------------
    @staticmethod
    def _camera_3d_enabled() -> bool:
        return os.environ.get("MECANUM_CAMERA_3D", "0") == "1"

    @staticmethod
    def _slam_voxel_supported() -> bool:
        """ADR-079: flag bật node fusion; checkbox chỉ quyết định có bake lúc Save."""
        return (os.environ.get("MECANUM_SLAM_VOXEL", "0") == "1"
                and os.environ.get("MECANUM_CAMERA_3D", "0") == "1")

    def _slam_voxel_enabled(self) -> bool:
        """ADR-094 Phase 5: tab đã bỏ; opt-in giờ là flag/env, không checkbox."""
        return self._slam_voxel_supported()

    @staticmethod
    def _global_voxel_supported() -> bool:
        """ADR-080: cần cả fusion ADR-079 lẫn depth camera để có cloud đã xác nhận."""
        return (os.environ.get("MECANUM_NAV_GLOBAL_VOXEL", "0") == "1"
                and os.environ.get("MECANUM_SLAM_VOXEL", "0") == "1"
                and os.environ.get("MECANUM_CAMERA_3D", "0") == "1")

    def _global_voxel_enabled(self) -> bool:
        """ADR-094 Phase 5: tab đã bỏ; opt-in giờ là flag/env, không checkbox."""
        return self._global_voxel_supported()

    def _on_slam_teleop_smoothing_toggled(self, checked: bool) -> None:
        """ADR-084: publish trạng thái opt-in cho laptop_controller."""
        self.ros.set_slam_teleop_smoothing(bool(checked))

    @staticmethod
    def _octomap_available() -> bool:
        try:
            get_package_share_directory("octomap_server")
            get_package_share_directory("mecanum_ai")
            return True
        except Exception:  # noqa: BLE001 — PackageNotFoundError
            return False

    def _start_octomap_view(self, localization_map: str) -> None:
        """ADR-029: AMCL + bản đồ có ``<map>_3d.bt`` ⇒ octomap chế độ XEM (RViz 3D thấy voxel đã lưu; không cập nhật map)."""
        if not (self._camera_3d_enabled() and self._octomap_available()):
            return
        if os.environ.get("MECANUM_NAV_MAP_3D", "0") != "1":      # ADR-048: lớp 3D đã lưu (màu cam) mặc định tắt
            return
        from .nav2_camera_3d import find_map_3d_bt
        bt = find_map_3d_bt(localization_map)
        if bt:
            self._start_process("octomap_view", ["ros2", "launch", "mecanum_ai", "octomap.launch.py",
                                                 f"map_file:={bt}"])

    def _start_octomap_with_slam(self) -> None:
        if not (self._camera_3d_enabled() and self._octomap_available()):
            return
        self._start_process("octomap", ["ros2", "launch", "mecanum_ai", "octomap.launch.py"])
        self.statusBar().showMessage("Bản đồ 3D (OctoMap) chạy cùng SLAM.", 5000)

    def _save_map_3d(self, target: str) -> None:
        """Lưu <target>_3d.bt + <target>_3d.yaml/.pgm khi octomap đang chạy; lỗi 3D không ảnh hưởng map 2D."""
        if not self._launch_alive("octomap"):
            return
        process = QProcess(self)
        self._map3d_save_process = process
        script = (
            f"timeout 20 ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:={shlex.quote(target)}_3d.bt"
            f" && timeout 20 ros2 run nav2_map_server map_saver_cli -t /map_3d_obstacles -f {shlex.quote(target)}_3d"
            # octomap_server phát /map_3d_obstacles VOLATILE → saver phải subscribe volatile và chờ bản kế tiếp.
            " --ros-args -p map_subscribe_transient_local:=false -p save_map_timeout:=10.0"
        )

        def done(exit_code: int, _status) -> None:
            ok = exit_code == 0 and Path(target + "_3d.bt").is_file() and Path(target + "_3d.yaml").is_file()
            self.statusBar().showMessage(
                f"Đã lưu bản đồ 3D: {Path(target).name}_3d.bt + _3d.yaml" if ok
                else "Không lưu được bản đồ 3D (map 2D vẫn đã lưu) — kiểm tra octomap_server.", 9000)

        process.finished.connect(done)
        process.start("bash", ["-c", script])

    def _map_directory(self) -> Path:
        directory = Path.home() / "maps"
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    def _preferred_saved_map_path(self) -> Optional[Path]:
        """Map ưu tiên mở lại: last-saved SAS → meta runtime → saved pre_nav mới.

        ADR-115: con trỏ `sas_last_saved.json` tách khỏi runtime meta. Save All /
        Chỉ lưu chỉ đổi con trỏ; chỉ khi nạp AMCL/Nav2 mới đổi
        `virtual_layer_meta.json`. Migration chọn pre_nav mới nhất nếu con trỏ
        chưa có, để không bỏ sót map đã lưu từ bản cũ.
        """
        from .map_files import is_occupancy_map_yaml
        maps_dir = self._map_directory()

        def valid(raw) -> Optional[Path]:
            try:
                candidate = Path(str(raw or "")).expanduser().resolve()
            except (OSError, TypeError, ValueError):
                return None
            if not candidate.is_file() or not is_occupancy_map_yaml(candidate):
                return None
            try:
                candidate.relative_to(maps_dir)
            except (AttributeError, ValueError):
                return None
            return candidate

        # 1) Map SAS vừa lưu gần nhất
        try:
            from .nav2_virtual import read_last_saved
            last = valid(read_last_saved().get("map_yaml"))
            if last is not None:
                return last
        except (OSError, TypeError, ValueError):
            pass

        # 2) Map runtime hiện tại (virtual_layer_meta.json)
        runtime = None
        try:
            from .nav2_virtual import META_PATH
            meta = json.loads(META_PATH.read_text(encoding="utf-8"))
            runtime = valid(meta.get("map_yaml"))
        except (OSError, TypeError, ValueError):
            pass

        # 3) Migration: pre_nav có manifest và mới hơn map runtime
        saved = []
        try:
            for entry in sas_map_editor.list_saved_maps(maps_dir):
                if entry.get("kind") != "pre_nav":
                    continue
                p = Path(str(entry.get("path", ""))).resolve()
                if not (p.parent / "map_manifest.json").is_file():
                    continue
                if valid(p) is None:
                    continue
                saved.append(p)
        except (OSError, TypeError, ValueError):
            saved = []
        if saved:
            newest = max(saved, key=lambda p: p.stat().st_mtime)
            if runtime is None or newest.stat().st_mtime > runtime.stat().st_mtime:
                return newest
        if runtime is not None:
            return runtime

        # 4) Fallback normalized như cũ, không chọn _preclean.
        candidates = [
            p for p in maps_dir.glob("*_normalized_4x.yaml")
            if "_preclean" not in p.stem and is_occupancy_map_yaml(p)
        ]
        if candidates:
            return max(candidates, key=lambda p: p.stat().st_mtime)
        return None

    def _map_basename(self) -> str:
        name = self.map_name.text().strip()
        safe = "".join(ch for ch in name if ch.isalnum() or ch in ("_", "-"))
        return safe or "mecanum_map"

    def refresh_saved_maps(
        self,
        preferred_path: Optional[Path] = None,
        *,
        reset_resume_selection: bool = False,
        exact: bool = False,
    ) -> None:
        """Populate single logical map selector for AMCL+Nav2.

        ``exact=True`` dùng khi cần chọn đúng file vừa ghi thay vì resolve lại
        theo ưu tiên ``_preclean``.
        """
        # QComboBox rỗng có bool() = False — dùng `or` ở đây từng làm hàm trả về
        # sớm ngay lúc khởi động, không nạp được danh sách map.
        combo = getattr(self, "map_combo", None)
        if combo is None:
            combo = getattr(self, "amcl_map_combo", None)
        if combo is None:
            return
        from .map_files import is_occupancy_map_yaml, list_logical_maps, slam_base_stem

        cur_data = combo.currentData()
        if preferred_path is None and not exact and cur_data and is_occupancy_map_yaml(cur_data):
            # Nút "Tải lại" cũng phải giữ đúng file đang chọn, không resolve lại sang _preclean.
            preferred_path = Path(str(cur_data))
        exact_path = (
            Path(preferred_path).resolve()
            if preferred_path and is_occupancy_map_yaml(preferred_path)
            else None
        )
        logical = list_logical_maps(self._map_directory(), preferred_path=exact_path)
        seen_paths = {Path(str(e["path"])).resolve() for e in logical}
        # ADR-094 Phase 5: Save All ghi map trong thư mục con *_pre_nav_*/map.yaml.
        # map_files.list_logical_maps chỉ quét cấp trên, nên bổ sung ở đây để map
        # vừa lưu xuất hiện ngay trong combo AMCL/Nav2 và ô chọn SAS.
        for sas_entry in sas_map_editor.list_saved_maps(self._map_directory()):
            if sas_entry.get("kind") != "pre_nav":
                continue
            sas_path = Path(str(sas_entry["path"])).resolve()
            if sas_path in seen_paths:
                continue
            seen_paths.add(sas_path)
            logical.append({
                "name": str(sas_entry["name"]),
                "path": sas_path,
                "resolution": float(sas_entry.get("resolution", 0.05)),
                "stem": sas_path.stem,
            })
        path_names = {
            Path(str(e["path"])).resolve(): str(e["name"]) for e in logical
        }
        preferred_base = None
        if exact_path:
            preferred_base = path_names.get(exact_path)
        if preferred_base is None and preferred_path:
            pp = Path(preferred_path)
            if is_occupancy_map_yaml(pp):
                preferred_base = slam_base_stem(pp.stem)

        current_base = None
        if cur_data:
            try:
                resolved = Path(str(cur_data)).resolve()
                current_base = path_names.get(resolved) or slam_base_stem(resolved.stem)
            except Exception:
                current_base = None
        target_base = preferred_base or current_base

        combo.blockSignals(True)
        combo.clear()
        combo.addItem("-- Chọn bản đồ --", "")
        for entry in logical:
            name = str(entry["name"])
            path = Path(str(entry["path"])).resolve()
            res = float(entry.get("resolution", 0.05))
            label = name
            combo.addItem(label, str(path))
            idx = combo.count() - 1
            combo.setItemData(idx, f"{path.name} ({res:.4f} m/ô)", Qt.ToolTipRole)
        if not target_base and logical:
            # chọn map sane mới nhất theo mtime file thật
            newest = max(logical, key=lambda e: Path(str(e["path"])).stat().st_mtime)
            target_base = str(newest["name"])
        if exact_path:
            for i in range(combo.count()):
                data = combo.itemData(i)
                if data and Path(str(data)).resolve() == exact_path:
                    combo.setCurrentIndex(i)
                    break
        elif target_base:
            for i in range(combo.count()):
                data = combo.itemData(i)
                if not data:
                    continue
                resolved = Path(str(data)).resolve()
                name = path_names.get(resolved) or slam_base_stem(resolved.stem)
                if name == target_base:
                    combo.setCurrentIndex(i)
                    break
        combo.blockSignals(False)

        # Giữ alias cũ nếu còn tồn tại; sas_map_combo là ô chọn mới trong nhóm SAS.
        for alias in ("amcl_map_combo", "nav_map_combo", "sas_map_combo"):
            other = getattr(self, alias, None)
            if other is not None and other is not combo:
                other.blockSignals(True)
                other.clear()
                for i in range(combo.count()):
                    other.addItem(combo.itemText(i), combo.itemData(i))
                other.setCurrentIndex(combo.currentIndex())
                other.blockSignals(False)

        selected_path = combo.currentData()
        if hasattr(self, "route_map_view"):
            self.load_overview_map(selected_path)
            self.load_overview_destinations(selected_path)
        self._update_map_selection_status()
        # Occupancy images (YAML/PGM) are sufficient for AMCL/Nav2, but SLAM
        # can only continue a previous session from slam_toolbox's serialized
        # pose graph (.posegraph + .data). Keep this selector separate so a
        # plain map image is never mistakenly presented as resumable state.
        if hasattr(self, "slam_resume_combo"):
            graphs = sorted(
                self._map_directory().glob("*.posegraph"),
                key=lambda p: p.name.lower(),
            )
            self.slam_resume_combo.blockSignals(True)
            old_data = self.slam_resume_combo.currentData()
            self.slam_resume_combo.clear()
            self.slam_resume_combo.addItem("-- Bản đồ mới --", "")
            for graph in graphs:
                base = graph.with_suffix("")
                if base.with_suffix(".data").is_file():
                    self.slam_resume_combo.addItem(graph.stem, str(base.resolve()))
            if reset_resume_selection:
                target = ""
            else:
                target = str(preferred_path.with_suffix("").resolve()) if preferred_path else old_data
            if target:
                idx = self.slam_resume_combo.findData(target)
                if idx >= 0:
                    self.slam_resume_combo.setCurrentIndex(idx)
            self.slam_resume_combo.blockSignals(False)
        self._refresh_normalized_map_visibility()

    def _select_slam_resume_map(self, index: int) -> None:
        base = self.slam_resume_combo.itemData(index)
        if base:
            self.map_name.setText(Path(base).name)

    def delete_selected_map(self, selector: QComboBox) -> None:
        """Delete a selected map and its related occupancy/SLAM files safely."""
        selected = selector.currentData()
        if not selected:
            QMessageBox.information(self, "Chưa chọn bản đồ", "Hãy chọn bản đồ cần xóa trước.")
            return
        if any(self._launch_alive(role) for role in ("slam", "localization", "navigation")):
            QMessageBox.warning(
                self,
                "Dừng SLAM/AMCL/Nav2 trước",
                "Để tránh xóa dữ liệu đang được sử dụng, hãy tắt SLAM, AMCL và Nav2 rồi xóa lại.",
            )
            return

        map_dir = self._map_directory().resolve()
        candidate = Path(str(selected)).expanduser()
        stem = candidate.stem
        from .map_files import deletion_stems, map_artifact_paths, slam_base_stem
        base_stem = slam_base_stem(stem)
        base = (map_dir / stem).resolve()
        if base.parent != map_dir:
            QMessageBox.warning(self, "Đường dẫn không hợp lệ", "Chỉ được xóa bản đồ trong ~/maps.")
            return

        existing: list[Path] = []
        for deletion_stem in deletion_stems(base_stem):
            existing.extend(map_artifact_paths(deletion_stem, map_dir))
        seen: set[Path] = set()
        unique_existing: list[Path] = []
        for path in existing:
            if path not in seen:
                seen.add(path)
                unique_existing.append(path)
        existing = unique_existing
        if not existing:
            self.refresh_saved_maps()
            QMessageBox.information(self, "Không tìm thấy tệp", "Các tệp của bản đồ này đã bị xóa.")
            return
        file_list = "\n".join(f"• {path.name}" for path in existing)
        answer = QMessageBox.question(
            self,
            "Xác nhận xóa bản đồ",
            f"Xóa bản đồ '{stem}' và các tệp liên quan sau?\n\n{file_list}\n\n"
            "Thao tác này không thể hoàn tác.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return
        try:
            for path in existing:
                path.unlink()
        except OSError as exc:
            self.refresh_saved_maps()
            QMessageBox.warning(self, "Xóa chưa hoàn tất", f"Không xóa hết được tệp bản đồ: {exc}")
            return
        self.refresh_saved_maps()
        self.statusBar().showMessage(f"Đã xóa bản đồ {stem} và các tệp liên quan.", 6000)

    def _link_overview_map_combo(self) -> None:
        """Ô chọn bản đồ ở hộp "Bản đồ" dùng CHUNG model với ``map_combo`` (mục Nav2) và đồng bộ hai chiều chỉ số."""
        overview = getattr(self, "overview_map_combo", None)
        main = getattr(self, "map_combo", None)
        if overview is None or main is None:
            return
        overview.setModel(main.model())
        overview.setCurrentIndex(main.currentIndex())

        def from_overview(index: int) -> None:
            if main.currentIndex() != index:
                main.setCurrentIndex(index)            # kích hoạt _sync_map_selection như khi chọn ở mục Nav2

        def from_main(index: int) -> None:
            if overview.currentIndex() != index:
                overview.blockSignals(True)
                overview.setCurrentIndex(index)
                overview.blockSignals(False)

        overview.currentIndexChanged.connect(from_overview)
        main.currentIndexChanged.connect(from_main)

    def _sync_map_selection(self, _index: int = 0) -> None:
        combo = getattr(self, "map_combo", None) or self.sender()
        if combo is None:
            return
        selected = combo.currentData()
        self.load_overview_map(selected)
        self.load_overview_destinations(selected)
        self._refresh_normalized_map_visibility()

    def load_overview_map(self, map_path: Optional[str]) -> None:
        if not map_path:
            self.route_map_view.map_image = QImage()
            self.route_map_view.map_path = None
            self.route_map_view.nodes = []
            self.route_map_view.edges = []
            self.route_map_view.update()
            return
        try:
            self.route_map_view.load_map(map_path)
            graph_path = Path(map_path).resolve().with_name(
                f"{Path(map_path).stem}_route_graph.geojson"
            )
            self.route_map_view.nodes = []
            self.route_map_view.edges = []
            if graph_path.is_file():
                self.route_map_view.load_graph(str(graph_path))
            if hasattr(self.ros, "publish_route_graph"):
                self.ros.publish_route_graph(self.route_map_view.nodes, self.route_map_view.edges)
            self.route_map_view.update()
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
            self.statusBar().showMessage(f"Không hiển thị được map: {exc}", 7000)

    def _destination_file(self, map_path: str) -> Path:
        map_file = Path(map_path).resolve()
        return map_file.with_name(f"{map_file.stem}_destinations.json")

    def set_overview_goal_from_map(self, x: float, y: float) -> None:
        self.overview_goal_x.setValue(x)
        self.overview_goal_y.setValue(y)
        self.route_map_view.selected_goal = (x, y)
        self.route_map_view.interactive_goal = False
        self.pick_destination_button.setText("Chọn điểm trên map")
        self.route_map_view.setCursor(Qt.ArrowCursor)
        self.route_map_view.update()

    def toggle_map_goal_pick(self) -> None:
        enabled = not self.route_map_view.interactive_goal
        self.route_map_view.interactive_goal = enabled
        self.route_map_view.setCursor(Qt.CrossCursor if enabled else Qt.ArrowCursor)
        self.pick_destination_button.setText("Nhấp vào map…" if enabled else "Chọn điểm trên map")

    def load_overview_destinations(self, map_path: Optional[str]) -> None:
        items = []
        self.overview_destinations_combo.blockSignals(True)
        self.overview_destinations_combo.clear()
        self.overview_destinations_combo.addItem("-- Điểm đến đã lưu --", None)
        self.route_map_view.named_destinations = []
        self.route_map_view.selected_goal = None
        if map_path:
            destination_file = self._destination_file(map_path)
            try:
                items = json.loads(destination_file.read_text(encoding="utf-8")) if destination_file.exists() else []
                for item in items:
                    name = str(item["label"])
                    point = {"label": name, "x": float(item["x"]), "y": float(item["y"]),
                             "theta": float(item.get("theta", 0.0))}
                    self.overview_destinations_combo.addItem(name, point)
                    self.route_map_view.named_destinations.append((name, point["x"], point["y"]))
            except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
                self.statusBar().showMessage(f"Không đọc được danh sách điểm đến: {exc}", 7000)
        self.overview_destinations_combo.blockSignals(False)
        self.route_map_view.update()
        self.publish_ai_map_context(map_path)
        if hasattr(self, "motion_points_table"):
            self.sync_motion_test_points(map_path, items)

    def select_overview_destination(self, index: int) -> None:
        point = self.overview_destinations_combo.itemData(index)
        if not point:
            return
        self.overview_destination_name.setText(point["label"])
        self.overview_goal_x.setValue(point["x"])
        self.overview_goal_y.setValue(point["y"])
        self.overview_goal_theta.setValue(point.get("theta", 0.0))
        self.route_map_view.selected_goal = (point["x"], point["y"])
        self.route_map_view.update()

    def clear_overview_goal_mark(self) -> None:
        self.route_map_view.selected_goal = None
        self.overview_destination_name.clear()
        self.route_map_view.update()

    def delete_overview_destination(self) -> None:
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        index = self.overview_destinations_combo.currentIndex()
        point = self.overview_destinations_combo.itemData(index)
        if not map_path or not point:
            self.statusBar().showMessage("Chọn một điểm đến đã lưu để xóa.", 3000)
            return
        path = self._destination_file(map_path)
        try:
            items = json.loads(path.read_text(encoding="utf-8")) if path.exists() else []
            items = [item for item in items if item.get("label") != point["label"]]
            temp_path = path.with_suffix(path.suffix + ".tmp")
            temp_path.write_text(json.dumps(items, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(temp_path, path)
            self.load_overview_destinations(map_path)
            self.overview_destination_name.clear()
            self.route_map_view.update()
            self.statusBar().showMessage(f"Đã xóa điểm đến '{point['label']}' khỏi map.", 5000)
        except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
            QMessageBox.warning(self, "Không xóa được điểm đến", str(exc))

    def delete_all_overview_destinations(self) -> None:
        """ADR-150: xoá mọi điểm đến đã lưu của map hiện tại (giữ bản sao .bak)."""
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        if not map_path:
            self.statusBar().showMessage("Chưa chọn map.", 3000)
            return
        loop_running = bool(getattr(self, "motion_test_active", False)) or (
            hasattr(self, "stop_delivery_loop_button") and self.stop_delivery_loop_button.isEnabled())
        if loop_running:
            self.statusBar().showMessage("Vòng lặp đang chạy — bấm ■ Dừng trước khi xóa điểm đến.", 6000)
            return
        path = self._destination_file(map_path)
        try:
            items = json.loads(path.read_text(encoding="utf-8")) if path.exists() else []
        except (OSError, json.JSONDecodeError) as exc:
            QMessageBox.warning(self, "Không đọc được điểm đến", str(exc))
            return
        if not items:
            self.statusBar().showMessage("Map này chưa có điểm đến nào để xóa.", 4000)
            return
        labels = ", ".join(str(item.get("label", "?")) for item in items[:10])
        answer = QMessageBox.question(
            self, "Xóa tất cả điểm đến",
            f"Xóa {len(items)} điểm đến ({labels}) của map này?\n"
            "Bản cũ được lưu ở map_destinations.json.bak.",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return
        try:
            shutil.copy2(path, path.with_name(path.name + ".bak"))
            temp_path = path.with_suffix(path.suffix + ".tmp")
            temp_path.write_text("[]", encoding="utf-8")
            os.replace(temp_path, path)
        except OSError as exc:
            QMessageBox.warning(self, "Không xóa được điểm đến", str(exc))
            return
        self.load_overview_destinations(map_path)
        self.overview_destination_name.clear()
        self.clear_overview_goal_mark()
        self.route_map_view.update()
        self.statusBar().showMessage(
            f"Đã xóa {len(items)} điểm đến. Chọn điểm trên map rồi bấm 'Lưu điểm đến' để gán lại.", 6000)

    def clear_overview_route_marks(self) -> None:
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        if not map_path:
            self.statusBar().showMessage("Chưa chọn map.", 3000)
            return
        graph_path = Path(map_path).resolve().with_name(f"{Path(map_path).stem}_route_graph.geojson")
        try:
            graph_path.write_text(json.dumps({"type": "FeatureCollection", "name": "graph", "features": []}, indent=2), encoding="utf-8")
            self.route_map_view.nodes = []
            self.route_map_view.edges = []
            self.route_map_view.selected_node_id = None
            self.route_map_view.update()
            self.ros.publish_route_graph([], [])
            self.statusBar().showMessage("Đã xóa và đồng bộ các dấu tuyến trên map, app và RViz.", 5000)
        except OSError as exc:
            QMessageBox.warning(self, "Không xóa được tuyến", str(exc))

    def save_overview_destination(self) -> None:
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        label = self.overview_destination_name.text().strip()
        if not map_path:
            QMessageBox.warning(self, "Chưa chọn map", "Chọn map Nav2 trước khi lưu điểm đến.")
            return
        if not label:
            QMessageBox.warning(self, "Thiếu nhãn", "Nhập tên cho điểm đến trước khi lưu.")
            return
        level = self._cost_level_at(self.overview_goal_x.value(), self.overview_goal_y.value())
        if level is not None and (level >= 99 or level < 0):
            answer = QMessageBox.question(
                self, "Điểm nằm trong vùng chi phí cao",
                "Điểm này nằm sát vật cản / trong dải chi phí cao (hoặc vùng chưa biết) — robot có thể không tới được.\n"
                "Vẫn lưu điểm này?", QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes:
                return
        path = self._destination_file(map_path)
        point = {"label": label, "x": self.overview_goal_x.value(), "y": self.overview_goal_y.value(),
                 "theta": self.overview_goal_theta.value()}
        try:
            items = json.loads(path.read_text(encoding="utf-8")) if path.exists() else []
            items = [item for item in items if item.get("label") != label]
            items.append(point)
            temp_path = path.with_suffix(path.suffix + ".tmp")
            temp_path.write_text(json.dumps(items, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(temp_path, path)
            self.load_overview_destinations(map_path)
            index = self.overview_destinations_combo.findText(label)
            if index >= 0:
                self.overview_destinations_combo.setCurrentIndex(index)
            self.statusBar().showMessage(f"Đã lưu điểm đến “{label}”.", 6000)
        except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
            QMessageBox.warning(self, "Không lưu được điểm đến", str(exc))

    # ---- Công cụ bản đồ như RViz (ADR-031) --------------------------------------------------------------------
    def select_map_tool(self, key: str, on: bool) -> None:
        if on:
            for other, button in self.map_tool_buttons.items():
                if other != key and button.isChecked():
                    button.blockSignals(True)
                    button.setChecked(False)
                    button.blockSignals(False)
            self.route_map_view.interactive_goal = False
            self.route_map_view.pose_tool = key
            self.route_map_view.setCursor(Qt.CrossCursor)
        elif self.route_map_view.pose_tool == key:
            self.route_map_view.pose_tool = None
            self.route_map_view.unsetCursor()

    def _release_map_tool(self) -> None:
        for button in self.map_tool_buttons.values():
            button.setChecked(False)          # như RViz: dùng một lần rồi trả về con trỏ thường

    def on_map_pose_tool(self, tool: str, x: float, y: float, yaw: float) -> None:
        self._release_map_tool()
        if tool == "initial":
            self.ros.send_initial_pose(x, y, yaw)
            self._remember_start_pose(x, y, yaw, "2D Pose Estimate (dashboard)")
            self.statusBar().showMessage(f"Đã gửi 2D Pose Estimate ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°).", 6000)
            return
        self.overview_goal_x.setValue(x)
        self.overview_goal_y.setValue(y)
        self.overview_goal_theta.setValue(yaw)
        if tool == "mark":
            name, ok = QInputDialog.getText(self, "Đặt tên điểm đến", "Tên (tự do, vd. Bàn làm việc):")
            if ok and name.strip():
                self.overview_destination_name.setText(name.strip())
                self.save_overview_destination()
            return
        if not self._launch_alive("navigation"):
            self.statusBar().showMessage("Bật Nav2 (tự bật AMCL) trước khi gửi đích.", 6000)
            return
        self.overview_destination_name.setText("Nav2 Goal" if tool == "nav2" else "2D Goal Pose")
        self.goal_x.setValue(x)
        self.goal_y.setValue(y)
        self.goal_theta.setValue(yaw)
        self.send_goal()

    def publish_ai_map_context(self, map_path) -> None:
        """Bản đồ đang dùng + điểm đến cho trợ lý AI (ADR-031; latched)."""
        dests = [self.overview_destinations_combo.itemData(i) for i in range(self.overview_destinations_combo.count())]
        self.ros.publish_ai_context({"map": Path(map_path).stem if map_path else "",
                                     "destinations": [d for d in dests if d]})

    def send_overview_destination(self) -> None:
        label = self.overview_destination_name.text().strip() or "điểm đã chọn"
        self.goal_x.setValue(self.overview_goal_x.value())
        self.goal_y.setValue(self.overview_goal_y.value())
        self.goal_theta.setValue(self.overview_goal_theta.value())
        if not self._launch_alive("navigation"):
            QMessageBox.warning(self, "Nav2 chưa chạy", "Bật Nav2 (tự bật AMCL) và đặt pose map trước khi gửi điểm đến.")
            return
        self.send_goal()
        self.statusBar().showMessage(
            f"Đã gửi goal '{label}' tại ({self.overview_goal_x.value():.2f}, {self.overview_goal_y.value():.2f}).",
            7000,
        )

    # ---- Trợ lý AI (ADR-030) ----------------------------------------------------------------
    def build_ai_assistant(self) -> QWidget:
        """Tab Trợ lý AI voice-only (ADR-101): trạng thái nghe, sóng âm, micro/TTS;
        không còn chat/ô nhập/lịch sử hội thoại. YOLO + map mirror vẫn ở cột phải."""
        from .ui_widgets import (AvatarDot, CHAT_FONT, MapMirrorView, MicButton, ToggleSwitch,
                                 WaveformView, YoloView)
        page = QWidget()
        page.setObjectName("aiPage")
        page.setStyleSheet(
            f"#aiPage{{background:#ffffff;font-family:'{CHAT_FONT}'}}"
            "#aiTopBar{background:#ffffff;border-bottom:1px solid #eceef1}"
            "#aiTitle{color:#1f2328;font-size:15px;font-weight:600}"
            "#aiSub{color:#6b7280;font-size:11px}"
            "QLabel[chip='1']{color:white;border-radius:10px;padding:3px 10px;font-size:11px;font-weight:600}"
            "#aiContext{color:#6b7280;font-size:11px}"
            "#aiComposer{background:#ffffff;border:1px solid #e5e7eb;border-radius:28px}"
            "#aiInput{border:none;font-size:14px;padding:8px 4px;background:transparent;color:#1f2328}"
            "#aiFoot QCheckBox{color:#4b5563;font-size:11px;spacing:5px}"
            "#aiFoot QCheckBox::indicator{width:26px;height:14px;border-radius:7px;background:#d1d5db}"
            "#aiFoot QCheckBox::indicator:checked{background:#10a37f}"
            "#aiHint{color:#9ca3af;font-size:10px}"
            "#aiVoiceStatus{color:#6b7280;font-size:11px}")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        top = QFrame()
        top.setObjectName("aiTopBar")
        tl = QHBoxLayout(top)
        tl.setContentsMargins(18, 10, 18, 10)
        tl.setSpacing(10)
        tl.addWidget(AvatarDot(34))
        titles = QVBoxLayout()
        titles.setSpacing(0)
        title = QLabel("Robot Mecanum")
        title.setObjectName("aiTitle")
        sub = QLabel("Mình là robot mecanum 4 bánh · nghĩ bằng bonsai-2 · nghe PhoWhisper · nói Microsoft HoaiMy · mắt: camera phía trước + LiDAR 360°")
        sub.setObjectName("aiSub")
        titles.addWidget(title)
        titles.addWidget(sub)
        tl.addLayout(titles, 1)
        self.ai_chip_state = QLabel("AI · TẮT")
        self.ai_chip_mode = QLabel("MODE · STOP")
        self.ai_chip_latency = QLabel("⚡ —")
        for chip in (self.ai_chip_state, self.ai_chip_mode, self.ai_chip_latency):
            chip.setProperty("chip", "1")
            chip.setFixedHeight(24)
            tl.addWidget(chip, 0, Qt.AlignVCenter)
        layout.addWidget(top)
        self.ai_context_line = QLabel("Robot: chưa có định vị · Nav2: chưa có đích")
        self.ai_context_line.setObjectName("aiContext")
        self.ai_context_line.setAlignment(Qt.AlignCenter)
        self.ai_context_line.setContentsMargins(0, 6, 0, 0)
        layout.addWidget(self.ai_context_line)

        # ADR-101: voice-only — không còn ChatView/ô nhập/lịch sử chat.
        # Trái: trạng thái nghe + sóng âm + nút micro/TTS. Phải: YOLO + map.
        body = QSplitter(Qt.Horizontal)
        body.setChildrenCollapsible(False)
        body.setHandleWidth(8)
        body.setStyleSheet("QSplitter::handle{background:transparent}")
        voice_col = QWidget()
        voice_col.setObjectName("aiVoicePanel")
        vl = QVBoxLayout(voice_col)
        vl.setContentsMargins(28, 24, 28, 20)
        vl.setSpacing(14)
        self.ai_voice_big = QLabel("●  ĐANG KHỞI ĐỘNG")
        self.ai_voice_big.setAlignment(Qt.AlignCenter)
        self.ai_voice_big.setStyleSheet("font-size:24px;font-weight:700;color:#0f766e")
        vl.addWidget(self.ai_voice_big)
        self.ai_wave = WaveformView()
        self.ai_wave.setMinimumHeight(150)
        self.ai_wave.hide()
        vl.addWidget(self.ai_wave, 1)
        self.ai_last_heard = QLabel("Chưa nghe câu nào.")
        self.ai_last_heard.setAlignment(Qt.AlignCenter)
        self.ai_last_heard.setWordWrap(True)
        self.ai_last_heard.setStyleSheet("font-size:16px;color:#374151;padding:10px")
        vl.addWidget(self.ai_last_heard)
        controls = QHBoxLayout()
        controls.addStretch(1)
        self.ai_mic_button = MicButton(52)
        self.ai_mic_button.toggled.connect(self.toggle_ai_mic)
        controls.addWidget(self.ai_mic_button)
        self.ai_tts_check = ToggleSwitch("Đọc trả lời")
        self.ai_tts_check.setChecked(os.environ.get("MECANUM_AI_TTS", "1") != "0")
        self.ai_tts_check.toggled.connect(lambda _on: self._push_ai_voice())
        controls.addWidget(self.ai_tts_check)
        controls.addStretch(1)
        vl.addLayout(controls)
        self.ai_voice_status = QLabel("Micro: đang khởi động")
        self.ai_voice_status.setObjectName("aiVoiceStatus")
        self.ai_voice_status.setAlignment(Qt.AlignCenter)
        self.ai_voice_status.setWordWrap(True)
        vl.addWidget(self.ai_voice_status)
        hint_label = QLabel("Chỉ cần nói. AI chỉ trả lời khi bạn hỏi; không tự chào, không tự đọc cảnh báo vật cản.")
        hint_label.setObjectName("aiHint")
        hint_label.setAlignment(Qt.AlignCenter)
        hint_label.setWordWrap(True)
        vl.addWidget(hint_label)
        side = QWidget()
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(4, 12, 18, 14)
        side_layout.setSpacing(12)
        self.ai_yolo_view = YoloView()
        self.ai_map_mirror = MapMirrorView(
            lambda: getattr(self, "route_map_view", None),
            status_text=lambda: self.normalized_map_status.text() if hasattr(self, "normalized_map_status") else "")
        side_layout.addWidget(self.ai_yolo_view, 1)
        side_layout.addWidget(self.ai_map_mirror, 1)
        body.addWidget(voice_col)
        body.addWidget(side)
        body.setStretchFactor(0, 11)
        body.setStretchFactor(1, 9)
        body.setSizes([1100, 900])
        layout.addWidget(body, 1)
        self.ros.signals.scene.connect(self.ai_yolo_view.setScene)
        self.ros.signals.scene_status.connect(self.ai_yolo_view.setStatus)
        self.ai_yolo_stream = None
        self.ai_yolo_timer = QTimer(page)
        self.ai_yolo_timer.setInterval(100)
        self.ai_yolo_timer.timeout.connect(self._pull_ai_yolo_frame)

        self.ai_level = self.ai_wave                  # tương thích tên cũ (thanh mức âm cũ)
        self.ros.signals.ai_voice_level.connect(self.on_ai_voice_level)
        self.ai_enabled = False
        self.ai_status = self.ai_chip_state           # tương thích tên cũ
        self._ai_last = {}
        self._set_ai_chip("off")
        self._refresh_ai_header()
        timer = QTimer(page)
        timer.setInterval(1000)
        timer.timeout.connect(self._refresh_ai_header)
        timer.start()
        return page

    def set_ai_yolo_view_active(self, active: bool) -> None:
        """Chỉ mở luồng khung YOLO (127.0.0.1:8092/yolo) khi tab AI đang hiện ⇒ node không mã hoá JPEG khi không ai xem."""
        if not hasattr(self, "ai_yolo_view"):
            return
        if active and self.ai_yolo_stream is None and os.environ.get("MECANUM_PERCEPTION", "0") == "1":
            port = os.environ.get("MECANUM_YOLO_PREVIEW_PORT", "8092")
            self.ai_yolo_stream = HttpMjpegCamera(f"http://127.0.0.1:{port}/yolo", self)
            self.ai_yolo_stream.start()
            self.ai_yolo_timer.start()
        elif not active and self.ai_yolo_stream is not None:
            self.ai_yolo_timer.stop()
            stream, self.ai_yolo_stream = self.ai_yolo_stream, None
            stream.requestInterruption()
            stream.wait(1500)

    def _pull_ai_yolo_frame(self) -> None:
        if self.ai_yolo_stream is not None:
            frame = self.ai_yolo_stream.take_latest_frame()
            if frame is not None:
                self.ai_yolo_view.setImage(frame)

    def on_ai_voice_level(self, source: int, values: list) -> None:
        """Biểu đồ sóng: mức âm micro (bạn) và giọng đọc (AI) từ voice_node."""
        if not hasattr(self, "ai_wave"):
            return
        if source == 1 or self.ai_mic_button.isChecked():
            self.ai_wave.show()
            self.ai_wave.push(source, values)
            if source == 0 and values:
                self.ai_mic_button.setLevel(max(values))

    AI_CHIP = {"off": ("AI · TẮT", "idle"), "loading": ("AI · ĐANG NẠP", "warn"), "ready": ("AI · SẴN SÀNG", "ok"),
               "thinking": ("AI · ĐANG NGHĨ…", "info"), "moving": ("ROBOT · ĐANG ĐI", "info"),
               "error": ("AI · LỖI", "alarm"), "stopped": ("ROBOT · ĐÃ DỪNG", "alarm")}

    def _set_ai_chip(self, key: str) -> None:
        text, kind = self.AI_CHIP.get(key, (f"AI · {key.upper()}", "idle"))
        self.ai_chip_state.setText(f"●  {text}")
        self.ai_chip_state.setStyleSheet(ui_theme.status_qss(kind, "3px 10px"))

    def _refresh_ai_header(self) -> None:
        mode = getattr(self, "mode", "STOP")
        self.ai_chip_mode.setText(f"MODE · {'AI' if mode == 'NL' else mode}")
        self.ai_chip_mode.setStyleSheet(ui_theme.status_qss("idle" if mode == "STOP" else "info", "3px 10px"))
        last = self._ai_last
        bits = [f"AI {last['ai']} s" if last.get("ai") is not None else "", f"giọng {last['asr']} s" if last.get("asr") else ""]
        self.ai_chip_latency.setText("⚡ " + (" · ".join(b for b in bits if b) or "—"))
        self.ai_chip_latency.setStyleSheet(ui_theme.status_qss("idle", "3px 10px"))
        pose = getattr(self.route_map_view, "robot_pose", None) if hasattr(self, "route_map_view") else None
        where = f"Robot: ({pose[0]:.2f}, {pose[1]:.2f}) m" if pose else "Robot: chưa có định vị"
        nav = self.nav_progress_label.text() if hasattr(self, "nav_progress_label") else ""
        self.ai_context_line.setText(f"{where} · {nav}")

    def _auto_start_ai_voice(self) -> None:
        """ADR-099: bật AI + micro một lần lúc mở app, không đổi mode NL."""
        if (os.environ.get("MECANUM_AI", "0") != "1"
                or os.environ.get("MECANUM_AI_ALWAYS_LISTEN", "1") == "0"):
            return
        if self._ai_autostart_attempts >= 3:
            return
        self._ai_autostart_attempts += 1
        if not self.ai_enabled:
            self.set_ai_enabled(True)
        self.ros.set_ai_voice(True, self.ai_tts_check.isChecked())
        if not self.ai_mic_button.isChecked():
            self.ai_mic_button.setChecked(True)
        if self._ai_autostart_attempts < 3:
            QTimer.singleShot(2000, self._auto_start_ai_voice)

    def toggle_ai_mic(self, on: bool) -> None:
        # ADR-099: bật micro chỉ bật assistant, KHÔNG tự đổi controller sang NL.
        if on and not self.ai_enabled:
            self.set_ai_enabled(True)
        self.ai_wave.setVisible(on)
        self._push_ai_voice()
        if on:
            self.ai_voice_status.setText("● Micro bật — đang lắng nghe")

    def _push_ai_voice(self) -> None:
        self.ros.set_ai_voice(self.ai_mic_button.isChecked(), self.ai_tts_check.isChecked())
        if not self.ai_mic_button.isChecked():
            self.ai_voice_status.setText("Micro: tắt")

    def on_ai_voice_state(self, data: dict) -> None:
        if not hasattr(self, "ai_voice_status"):
            return
        names = {"listening": "●  ĐANG LẮNG NGHE", "hearing": "●  NGHE THẤY TIẾNG NÓI…",
                 "transcribing": "… ĐANG NHẬN DẠNG", "speaking": "♫  ĐANG NÓI",
                 "loading": "… ĐANG NẠP MÔ HÌNH", "ignored": "BỎ QUA (KHÔNG RÕ)",
                 "tts_ready": "GIỌNG ĐỌC SẴN SÀNG", "error": "⚠  LỖI", "off": "MICRO: TẮT"}
        status = str(data.get("status", ""))
        text = names.get(status, status.upper() or "ĐANG CHỜ")
        if hasattr(self, "ai_voice_big"):
            self.ai_voice_big.setText(text)
            color = "#b42318" if status == "error" else ("#0f766e" if status in ("listening", "hearing", "speaking") else "#374151")
            self.ai_voice_big.setStyleSheet(f"font-size:24px;font-weight:700;color:{color}")
        detail = f": {data['detail']}" if data.get("detail") and status in ("error", "loading", "tts_ready", "ignored") else ""
        level = ""
        if data.get("rms") is not None and data.get("threshold") is not None:
            level = f" · mic {float(data['rms']):.3f}/{float(data['threshold']):.3f}"
        if data.get("speaker") is not None:
            level += " · speaker ON" if data.get("speaker") else ""
        self.ai_voice_status.setText(text.lower().capitalize() + detail + level)
        self.ai_wave.idle_text = {"transcribing": "Đang nhận dạng…", "loading": "Đang nạp mô hình…"}.get(status, "Đang lắng nghe…")
        if status == "speaking":
            self.ai_wave.show()
        elif status in ("off", "listening") and not self.ai_mic_button.isChecked():
            self.ai_wave.hide()

    def on_ai_voice_transcript(self, data: dict) -> None:
        text = str(data.get("text", "")).strip()
        if not text:
            return
        self._ai_last["asr"] = data.get("asr_s")
        self._set_ai_chip("thinking")
        if hasattr(self, "ai_last_heard"):
            sp = data.get("speaker_score")
            who = f" · giọng chủ {float(sp):.2f}" if sp is not None else ""
            self.ai_last_heard.setText(f'Nghe: “{text}”{who}')
        sp = data.get("speaker_score")
        who = f", giọng chủ {float(sp):.2f}" if sp is not None else ""
        self.ai_voice_status.setText(
            f"Đã nghe ({data.get('asr_s', '?')} s, {data.get('device', 'cpu')}{who}). AI đang xử lý…")

    def set_ai_enabled(self, enabled: bool) -> None:
        if not hasattr(self, "ai_status"):
            return
        if not enabled:
            # DỪNG KHẨN / người dùng tắt: huỷ auto-start, không tự bật lại.
            self._ai_autostart_attempts = 999
        if not enabled and self.ai_mic_button.isChecked():
            self.ai_mic_button.setChecked(False)          # nút đỏ: tắt luôn micro
        self.ai_enabled = bool(enabled)
        self.ros.set_ai_enabled(self.ai_enabled)
        # ADR-100: voice-first. Bật AI là bật TTS (trừ khi người dùng tắt rõ ràng).
        self.ros.set_ai_voice(self.ai_mic_button.isChecked() if enabled else False,
                              self.ai_tts_check.isChecked() if enabled else False)
        if enabled and hasattr(self, "pwm_slider"):
            # ADR-035: tốc độ AI theo thanh kéo PWM; topic không latched ⇒ phát lại khi bật AI.
            self.ros.set_manual_pwm_limit(self.pwm_slider.value())
        self._set_ai_chip("loading" if enabled else "off")

    def start_ai_assistant(self) -> None:
        """Nút AI/NL: bật trợ lý và cho phép điều khiển; đang Nav2 thì giữ NAV."""
        if self.free_drive_mode and os.environ.get("MECANUM_AI", "0") != "1":
            QMessageBox.information(
                self, "Free-drive chưa bật AI",
                "Mode --free chỉ lái tay + YOLO, không có trợ lý AI/micro.\n\n"
                "Hãy khởi động lại bằng:\n"
                "    ./run_robot.sh --free-ai\n\n"
                "Sau đó bấm AI để điều khiển bằng lời.",
            )
            return
        if not (self.mode == "NAV" and self._launch_alive("navigation")):
            self.set_mode("NL")
        self.set_ai_enabled(True)
        self.tabs.setCurrentWidget(self.ai_tab)
        if not self.ai_mic_button.isChecked():
            self.ai_mic_button.setChecked(True)
        self._push_ai_voice()

    def _ai_status_message(self, text: str) -> None:
        if hasattr(self, "ai_voice_status"):
            self.ai_voice_status.setText(text)
        self.statusBar().showMessage(text, 6000)

    def on_ai_reply(self, data: dict) -> None:
        """ADR-101: không hiển thị chat nữa; chỉ cập nhật trạng thái/chip.

        Câu trả lời vẫn đi qua /ai/reply để voice_node đọc; dashboard không vẽ
        lịch sử hội thoại.
        """
        if not hasattr(self, "ai_chip_state"):
            return
        status = str(data.get("status", ""))
        if data.get("latency_s") is not None:
            self._ai_last["ai"] = data["latency_s"]
        self._set_ai_chip({"ok": "ready", "done": "ready", "refused": "ready", "timeout": "ready"}.get(status, status)
                          if status else "ready")
        if status == "error":
            self._ai_status_message("AI lỗi — kiểm tra Ollama/edge-tts trong terminal.")
        elif status in ("done", "ok", "refused"):
            self.ai_voice_status.setText("● Đang lắng nghe — AI đã trả lời bằng giọng nói")

    def on_ai_action(self, data: dict) -> None:
        kind = str(data.get("type", ""))
        if kind == "estop":
            # AI/LiDAR thấy lối đi bị chắn ⇒ STOP như nút đỏ, nhưng giữ AI bật để bạn tiếp tục nói chuyện.
            self.set_mode("STOP")
            self.statusBar().showMessage(f"AI dừng robot: {data.get('reason', '')}", 8000)
        elif kind == "relative":
            # ADR-031: lệnh ngắn của AI khi đang Nav2 ⇒ goal tương đối qua cùng một chủ goal (Nav2 + costmap tự tránh vật)
            if not self._launch_alive("navigation"):
                self._ai_status_message("AI: Nav2 chưa chạy.")
                return
            from .nav_goal_math import body_offset_to_relative
            dist, bearing = body_offset_to_relative(float(data.get("dx", 0.0)), float(data.get("dy", 0.0)))
            self.set_mode("NAV")
            self.ros.navigate_relative(dist, bearing, float(data.get("dyaw", 0.0)), label=str(data.get("label", "AI")))
        elif kind == "goto":
            label = str(data.get("label", ""))
            index = self.overview_destinations_combo.findText(label) if hasattr(self, "overview_destinations_combo") else -1
            if index < 0:
                self._ai_status_message(f"AI: không thấy “{label}” trong điểm đến của bản đồ đang dùng.")
                return
            if not self._launch_alive("navigation"):
                self._ai_status_message("AI: Nav2 chưa chạy — bấm Bật Nav2 trước rồi nói lại.")
                return
            self.overview_destinations_combo.setCurrentIndex(index)
            self.select_overview_destination(index)
            self.send_overview_destination()

    def start_delivery_loop(self) -> None:
        """▶ Chạy vòng lặp: mỗi điểm đã lưu được ĐẾN đúng N lần (NavigateToPose từng điểm, thứ tự A,B,C,A,B,C…).

        Dùng bộ chạy của tab Kiểm thử && Báo cáo ⇒ mỗi lần đến tự ghi số liệu (sai số điểm cuối, LiDAR, độ trễ…).
        """
        if self.motion_test_active:
            return
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        if not map_path:
            QMessageBox.warning(self, "Chưa chọn bản đồ", "Chọn bản đồ trước khi chạy vòng lặp.")
            return
        if not self._launch_alive("navigation"):
            QMessageBox.warning(self, "Nav2 chưa chạy", "Bấm Bật Nav2 (tự bật AMCL) trước khi chạy vòng lặp.")
            return
        if not self.nav2_action_ready or not self._has_fresh_nav_scan():
            QMessageBox.warning(
                self,
                "Nav2 chưa sẵn sàng",
                "Chưa chạy vòng lặp để tránh Nav2 lập kế hoạch khi action server hoặc LiDAR/TF chưa sẵn sàng.\n\n"
                + self._nav_scan_diagnostic(),
            )
            return
        try:
            raw_points = json.loads(self._destination_file(map_path).read_text(encoding="utf-8"))
            points = [(float(p["x"]), float(p["y"]), float(p.get("theta", 0.0))) for p in raw_points]
            labels = [str(p.get("label", "")).strip() or f"Goal {i + 1}" for i, p in enumerate(raw_points)]
        except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            QMessageBox.warning(self, "Không đọc được điểm đến", str(exc))
            return
        if not points:
            QMessageBox.warning(self, "Chưa có điểm đến", "Lưu ít nhất một điểm đến trên bản đồ.")
            return
        # Điểm lưu thường có theta=0 làm chỗ giữ: hướng đầu xe theo chặng đi tiếp tới điểm kế (không quay vô ích).
        if len(points) > 1:
            oriented = []
            for index, (x, y, theta) in enumerate(points):
                nx, ny, _ = points[(index + 1) % len(points)]
                if math.hypot(nx - x, ny - y) >= 1e-6:
                    theta = math.atan2(ny - y, nx - x)
                oriented.append((x, y, theta))
            points = oriented
        rounds = int(self.delivery_loop_count.value())
        infinite = rounds == 0
        attempts = 1 if infinite else rounds
        test_points = [TestPoint(label, x, y, theta, attempts) for label, (x, y, theta) in zip(labels, points)]
        self._start_motion_test(test_points, loop_count=attempts, infinite=infinite)
        if self.motion_test_active:
            self._update_loop_status()

    def stop_delivery_loop(self) -> None:
        if self.motion_test_active:
            self.stop_motion_test(message="Đã dừng vòng lặp theo yêu cầu.")

    @property
    def delivery_loop_active(self) -> bool:
        return bool(getattr(self, "motion_test_active", False) and getattr(self, "motion_loop_active", 0))

    def _log_lifecycle(self, message: str) -> None:
        """ADR-088: log fallback ra terminal để lần sau biết dừng ở bước nào."""
        print(f"[ADR-088] {message}", flush=True)

    def _lifecycle_state_direct(self, node: str) -> str:
        """ADR-090: đọc state qua participant rclpy có sẵn của dashboard."""
        ros = getattr(self, "ros", None)
        if ros is None or not hasattr(ros, "lifecycle_state_id"):
            return ""
        try:
            # ADR-117: dưới tải RViz/llvmpipe, response get_state có thể tới
            # muộn hơn 2 s; chờ 4 s để recovery không bỏ qua node đang active.
            state_id = int(ros.lifecycle_state_id(node, timeout=4.0))
        except Exception:
            return ""
        return LIFECYCLE_STATE_NAMES.get(state_id, "")

    def _lifecycle_transition_direct(self, node: str, transition_id: int) -> bool:
        """ADR-090: configure/activate qua rclpy; CLI chỉ là fallback cuối."""
        ros = getattr(self, "ros", None)
        if ros is None or not hasattr(ros, "lifecycle_transition"):
            return False
        try:
            # ADR-117: change_state của collision_monitor/nav2 có thể trễ >4 s
            # khi app full + RViz đang dựng costmap; 10 s vẫn hữu hạn và có
            # retry định kỳ ở start_nav2.
            return bool(ros.lifecycle_transition(node, transition_id, timeout=10.0))
        except Exception:
            return False

    def _ros2_lifecycle(self, args, timeout: float = 6.0) -> str:
        """ADR-088: chạy `ros2 lifecycle` không dùng daemon (daemon có thể stale).

        `--no-daemon` bắt CLI discovery trực tiếp qua Discovery Server; đây là
        điểm khác giữa fallback ADR-087 (thất bại) và ADR-088.
        """
        try:
            result = subprocess.run(
                ["ros2", "lifecycle", *args, "--no-daemon", "--spin-time", "2"],
                capture_output=True, text=True, timeout=timeout,
            )
        except (OSError, subprocess.SubprocessError):
            return ""
        return (result.stdout or "").strip()

    def _lifecycle_state(self, node: str) -> str:
        text = self._ros2_lifecycle(["get", f"/{node}"], timeout=5.0)
        return text.split()[0].lower() if text else ""

    def _recover_lifecycle_nodes(self, role: str, nodes, selected_map=None):
        """ADR-088/090: đưa node về ACTIVE, retry có giới hạn, không dùng daemon.

        ADR-090 thử client rclpy có sẵn trước, CLI `--no-daemon` chỉ là lớp cuối.
        Poll tối đa 18 s cho toàn bộ danh sách, xử lý cả state chuyển tiếp
        (`configuring`/`activating`) thay vì coi là thất bại, và ghi log từng bước.
        Không restart tiến trình, không gửi goal/cmd_vel.
        """
        if not self._launch_alive(role):
            return [], []
        if selected_map and getattr(self, "localization_map", None) != selected_map:
            return [], []
        if getattr(self, "_lifecycle_recovery_busy", False):
            self._log_lifecycle(f"{role}: có lần recover khác đang chạy, bỏ qua")
            return [], []
        self._lifecycle_recovery_busy = True
        recovered, failed = [], []
        # ADR-148: ~10 s per node (max 90 s). With slow DDS service replies each activate took
        # 5-6 s, so the old fixed 18 s only reached 3 of 8 Nav2 nodes and bt_navigator stayed inactive.
        budget_s = lifecycle_recovery_budget_s(len(nodes))
        deadline = time.monotonic() + budget_s
        self._log_lifecycle(
            f"{role}: bắt đầu recover {len(nodes)} node (rclpy-first, CLI fallback, deadline {budget_s:.0f}s)"
        )
        try:
            for node in nodes:
                if not self._launch_alive(role):
                    self._log_lifecycle(f"{role}: launch đã tắt, dừng recover")
                    break
                if time.monotonic() >= deadline:
                    failed.append((node, "deadline"))
                    continue
                final_state = ""
                was_active = False
                first_observation = True
                while time.monotonic() < deadline and self._launch_alive(role):
                    state = self._lifecycle_state_direct(node) or self._lifecycle_state(node)
                    if first_observation:
                        was_active = state.startswith("active")
                        first_observation = False
                    if state.startswith("active"):
                        final_state = state
                        break
                    if state.startswith("unconfigured"):
                        self._log_lifecycle(f"{role}/{node}: configure (state={state})")
                        if not self._lifecycle_transition_direct(node, Transition.TRANSITION_CONFIGURE):
                            self._ros2_lifecycle(["set", f"/{node}", "configure"], timeout=6.0)
                    elif state.startswith("inactive"):
                        self._log_lifecycle(f"{role}/{node}: activate (state={state})")
                        if not self._lifecycle_transition_direct(node, Transition.TRANSITION_ACTIVATE):
                            self._ros2_lifecycle(["set", f"/{node}", "activate"], timeout=6.0)
                    elif state.startswith(("configuring", "activating", "cleaningup", "shuttingdown")):
                        self._log_lifecycle(f"{role}/{node}: đang chuyển {state}, chờ")
                    else:
                        self._log_lifecycle(
                            f"{role}/{node}: state={state or 'unknown'}, chờ discovery"
                        )
                    time.sleep(0.5)
                if not final_state:
                    final_state = self._lifecycle_state_direct(node) or self._lifecycle_state(node)
                if was_active:
                    self._log_lifecycle(f"{role}/{node}: đã ACTIVE từ đầu, bỏ qua")
                    continue
                if final_state.startswith("active"):
                    recovered.append(node)
                    self._log_lifecycle(f"{role}/{node}: ACTIVE")
                else:
                    failed.append((node, final_state or "unknown"))
                    self._log_lifecycle(f"{role}/{node}: chưa active ({final_state or 'unknown'})")
        finally:
            self._lifecycle_recovery_busy = False
        return recovered, failed

    def _run_lifecycle_recovery_async(self, role: str, nodes, selected_map=None) -> None:
        """ADR-088: chạy recover trong thread nền, phát signal về UI thread."""
        if not self._launch_alive(role):
            return
        if selected_map and getattr(self, "localization_map", None) != selected_map:
            return
        if getattr(self, "_lifecycle_recovery_scheduled", False):
            self._log_lifecycle(f"{role}: đã có lần recover đang chờ, bỏ qua")
            return
        self._lifecycle_recovery_scheduled = True

        def worker():
            try:
                recovered, failed = self._recover_lifecycle_nodes(role, nodes, selected_map)
            finally:
                self._lifecycle_recovery_scheduled = False
            self.lifecycle_recovery_done.emit(role, recovered, failed, selected_map)

        threading.Thread(
            target=worker, name=f"adr088-{role}-lifecycle", daemon=True
        ).start()

    def _on_lifecycle_recovery_done(self, role, recovered, failed, selected_map=None) -> None:
        """ADR-088: cập nhật nhãn/status trên UI thread sau khi worker kết thúc."""
        if role == "localization":
            if not failed:
                name = Path(selected_map).name if selected_map else "AMCL"
                self._set_status_label(self.amcl_status, f"AMCL: đang chạy ({name})", "#4a148c")
                self.statusBar().showMessage(
                    "Đã khôi phục lifecycle localization: "
                    + (", ".join(recovered) if recovered else "đều đã active")
                    + ". Map/map→odom đang lên.", 9000,
                )
            else:
                self.amcl_status.setText("AMCL: lỗi map_server (xem log)")
                self.statusBar().showMessage(
                    "CẢNH BÁO: localization chưa active sau recover ("
                    + ", ".join(f"{n} ({s})" for n, s in failed)
                    + "). Xem log localization / terminal [ADR-088].", 15000,
                )
            if not self.map_pose_received:
                self.statusBar().showMessage(
                    "AMCL chưa có map→odom. Nếu map_server đã active, bấm 'Đặt vị trí đầu (AMCL)' hoặc 2D Pose Estimate.",
                    10000,
                )
            return
        self._navigation_recovery_failed = [n for n, _s in failed]
        if recovered:
            self.statusBar().showMessage(
                "Đã khôi phục lifecycle Nav2: " + ", ".join(recovered), 8000
            )
        if hasattr(self, "nav_status"):
            total = len(NAVIGATION_LIFECYCLE_NODES)
            if failed:
                # ADR-149: show progress so the user waits instead of stopping Nav2 mid-recovery.
                ready = max(0, total - len(failed))
                self._set_status_label(
                    self.nav_status,
                    f"Nav2 đang khởi động: {ready}/{total} phần (còn: "
                    + ", ".join(n for n, _s in failed) + ") — đợi, chưa nhận goal",
                    "#8b0000",
                )
            elif recovered:
                self._set_status_label(
                    self.nav_status, f"Nav2: sẵn sàng ({total}/{total} phần) — có thể gửi goal", "#1b5e20"
                )
        if failed:
            self.statusBar().showMessage(
                "Nav2 chưa active: " + ", ".join(f"{n} ({s})" for n, s in failed)
                + ". Xem log navigation launch / terminal [ADR-088].", 12000,
            )

    def _check_navigation_health(self) -> None:
        """ADR-087/088: fallback sau khi lifecycle manager đã có thời gian startup.

        ``nav2_action_ready`` only proves bt_navigator's NavigateToPose action
        exists. Collision Monitor is a separate lifecycle manager and can stay
        inactive while the action server is ready. Skipping recovery here left
        the robot with no /cmd_vel_safe, so controller_server aborted every goal
        with "Failed to make progress". Always check the full node list.
        """
        if not self._launch_alive("navigation"):
            return
        age = time.monotonic() - float(getattr(self, "navigation_started_at", 0.0) or 0.0)
        if age < 55.0:
            return
        attempts = int(getattr(self, "_navigation_recovery_attempts", 0))
        # ADR-148/149: Humble's lifecycle manager waits forever when a change_state reply is lost,
        # so retry (max 5) while the previous pass left nodes inactive; never overlap a running pass.
        if attempts >= NAVIGATION_RECOVERY_MAX_ATTEMPTS:
            return
        if attempts >= 1 and not getattr(self, "_navigation_recovery_failed", None):
            return
        if getattr(self, "_lifecycle_recovery_scheduled", False):
            return
        self._navigation_recovery_attempts = attempts + 1
        selected = (self.nav_map_combo.currentData()
                    if hasattr(self, "nav_map_combo") else None)
        if selected and getattr(self, "localization_map", None) != str(Path(selected).resolve()):
            return
        targets = (NAVIGATION_LIFECYCLE_NODES if attempts == 0 else
                   navigation_recovery_targets(getattr(self, "_navigation_recovery_failed", None)))
        self._run_lifecycle_recovery_async("navigation", targets)

    def _start_launch(self, role: str, launch_file: str, extra=None) -> subprocess.Popen:
        self._stop_launch(role)
        args = ["ros2", "launch", "mecanum_robot", launch_file]
        if extra:
            args.extend(extra)
        if launch_file == "navigation.launch.py":
            # ADR-051: `LƯU` đã ghi file form có ≥ 1 hình ⇒ bật plugin hình học ảo lúc launch.
            from .nav2_virtual import forms_shape_count, preferred_costmap_profile_path
            if forms_shape_count() > 0:
                args.append("virtual_layer:=true")
            # Một nguồn sự thật: profile cạnh map đang dùng, không phải meta của map cũ.
            # Dashboard không có self.map_yaml — dùng localization_map/combo làm nguồn.
            map_for_profile = getattr(self, "localization_map", None)
            if not map_for_profile:
                combo = getattr(self, "nav_map_combo", None)
                if combo is None:
                    combo = getattr(self, "map_combo", None)
                if combo is not None:
                    map_for_profile = combo.currentData()
            profile = preferred_costmap_profile_path(map_for_profile)
            args.append(f"costmap_profile:={profile}")
        if launch_file == "navigation.launch.py" and os.environ.get("MECANUM_CAMERA_3D", "0") == "1":
            # ADR-017: VoxelLayer từ /camera/points_3d (camera_3d.launch do app.py chạy).
            args.append("camera_3d:=true")
            # ADR-048: bản đồ vật cản 3D camera đã lưu (<map>_3d.yaml) rất nhiễu (quan_3d: 3086 ô giả) ⇒ phủ costmap, planner hết đường.
            # Chỉ nạp khi bật rõ MECANUM_NAV_MAP_3D=1 (hoặc chỉ định MECANUM_CAMERA_3D_MAP).
            map_3d = os.environ.get("MECANUM_CAMERA_3D_MAP", "").strip()
            if not map_3d and os.environ.get("MECANUM_NAV_MAP_3D", "0") == "1":
                from .nav2_camera_3d import find_map_3d
                map_3d = find_map_3d(getattr(self, "localization_map", None)) or ""
            if map_3d:
                args.append(f"camera_3d_map:={map_3d}")
        if launch_file == "navigation.launch.py" and self._global_voxel_enabled():
            # ADR-080: global VoxelLayer đọc cloud đã xác nhận của ADR-079 (không phải depth raw).
            args.append("voxel_global:=true")
        # ADR-152: Nav2/AMCL/SLAM chỉ discover qua server cục bộ (None = giữ env cũ khi server cục bộ không chạy).
        from .local_discovery import role_env
        process = subprocess.Popen(args, start_new_session=True, env=role_env(role))
        self.nav_processes[role] = process
        from .process_groups import register
        register(process.pid, f"dashboard:{role}")
        return process

    def _start_process(self, role: str, args: List[str]) -> subprocess.Popen:
        """Start a dashboard-owned process group so it is reaped on app exit."""
        self._stop_launch(role)
        process = subprocess.Popen(args, start_new_session=True)
        self.nav_processes[role] = process
        from .process_groups import register
        register(process.pid, f"dashboard:{role}")
        return process

    def _stop_launch(self, role: str) -> None:
        """Stop the launch group even when its leader already exited.

        ``process.poll() is not None`` only proves the ``ros2 launch`` parent
        exited; lifecycle managers and Nav2 servers can remain alive in the
        same process group.  Starting another navigation launch then creates
        two lifecycle managers, which race ``change_state`` and leave
        controller_server inactive.  Always stop the registered role group.
        """
        from . import process_groups

        process = self.nav_processes.pop(role, None)
        process_groups.stop_named(
            f"dashboard:{role}", sigint_s=2.0, sigterm_s=1.0
        )
        if process is None:
            return
        process_groups.stop_groups(
            [process.pid], sigint_s=2.0, sigterm_s=1.0
        )
        try:
            process.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            pass

    def _launch_alive(self, role: str) -> bool:
        process = self.nav_processes.get(role)
        return process is not None and process.poll() is None

    def stop_all_navigation(self) -> None:
        """Kill every dashboard-owned launch tree (also runs on window close)."""
        if getattr(self, "motion_test_active", False):
            self.stop_motion_test(message="Đã dừng kiểm thử khi đóng ứng dụng.")
        for role in list(self.nav_processes):
            self._stop_launch(role)

    def _set_status_label(self, label: QLabel, text: str, background: str) -> None:
        """ADR-043: ô trạng thái nền nhạt + chấm màu (màu cũ truyền vào được ánh xạ sang ok/warn/alarm/idle/info)."""
        kind = ui_theme.status_kind(background)
        label.setText(text if text.startswith("●") else f"●  {text}")
        self._apply_status_style(label, kind, ui_theme.status_qss(kind, "3px 10px"))

    def build_navigation(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)

        # ADR-093 hotfix: cột trái có thông số SLAM + SAS + định vị + tay cầm +
        # quy trình; nếu dựng trực tiếp thì QVBoxLayout ép nhóm SAS cuối cùng
        # xuống height=0 (nút "Mở SAS Map Editor" vô hình). Bọc trong scroll
        # area để mọi nhóm giữ chiều cao tự nhiên và vẫn tới được bằng chuột.
        left_widget = QWidget()
        left = QVBoxLayout(left_widget)

        map_box = QGroupBox("1) LẬP BẢN ĐỒ — SLAM Toolbox, sau đó LƯU")
        map_layout = QVBoxLayout(map_box)
        name_row = QHBoxLayout()
        name_row.addWidget(QLabel("Tên bản đồ:"))
        self.map_name = QLineEdit("mecanum_map")
        name_row.addWidget(self.map_name, 1)
        map_layout.addLayout(name_row)
        resume_row = QHBoxLayout()
        resume_row.addWidget(QLabel("Tiếp tục từ pose graph đã lưu:"))
        self.slam_resume_combo = QComboBox()
        self.slam_resume_combo.currentIndexChanged.connect(self._select_slam_resume_map)
        resume_row.addWidget(self.slam_resume_combo, 1)
        resume_refresh = QPushButton("Tải lại")
        resume_refresh.clicked.connect(self.refresh_saved_maps)
        resume_row.addWidget(resume_refresh)
        delete_resume_map = QPushButton("Xóa map")
        delete_resume_map.clicked.connect(
            lambda: self.delete_selected_map(self.slam_resume_combo)
        )
        resume_row.addWidget(delete_resume_map)
        map_layout.addLayout(resume_row)
        resume_hint = QLabel(
            "Chỉ các bản đồ đã lưu kèm pose graph mới tiếp tục được SLAM. "
            "Sau khi lưu, lựa chọn mặc định trở về Bản đồ mới. Nếu tiếp tục pose graph, "
            "robot phải ở gần vị trí bắt đầu/dock cũ."
        )
        resume_hint.setWordWrap(True)
        hint(resume_hint)
        map_layout.addWidget(resume_hint)
        slam_row = QHBoxLayout()
        slam_start = QPushButton("Bắt đầu lập bản đồ (SLAM)")
        set_role(slam_start, "success")
        slam_start.clicked.connect(self.start_slam)
        slam_stop = QPushButton("Dừng SLAM")
        slam_stop.clicked.connect(self.stop_slam)
        slam_row.addWidget(slam_start, 2)
        slam_row.addWidget(slam_stop, 1)
        map_layout.addLayout(slam_row)
        save_button = QPushButton("LƯU BẢN ĐỒ hiện tại")
        set_role(save_button, "primary")
        save_button.clicked.connect(self.save_map)
        map_layout.addWidget(save_button)

        sas_box = QGroupBox("SAS Map Editor — chỉnh map sau SLAM")
        sas_layout = QVBoxLayout(sas_box)
        sas_map_row = QHBoxLayout()
        sas_map_row.addWidget(QLabel("Map ~/maps:"))
        self.sas_map_combo = QComboBox()
        self.sas_map_combo.setToolTip(
            "Map SLAM đã lưu và cả thư mục *_pre_nav_* do SAS Save All ghi."
        )
        sas_map_row.addWidget(self.sas_map_combo, 1)
        sas_refresh = QPushButton("Tải lại")
        sas_refresh.clicked.connect(self.refresh_saved_maps)
        sas_map_row.addWidget(sas_refresh)
        sas_layout.addLayout(sas_map_row)
        sas_btn_row = QHBoxLayout()
        sas_open = QPushButton("Mở SAS với map này")
        set_role(sas_open, "primary")
        sas_open.clicked.connect(lambda: self.open_sas_map_editor(map_path=self._selected_sas_map()))
        sas_btn_row.addWidget(sas_open, 1)
        sas_layout.addLayout(sas_btn_row)
        sas_hint = QLabel(
            "Trong SAS, bấm SAVE để ghi map mới vào ~/maps và gửi thẳng sang mục Nav2 (tự bật AMCL). "
            "Nếu AMCL/Nav2 đang chạy, dashboard sẽ hỏi trước khi dừng và nạp map mới; "
            "Save All chỉ là bản backup, không tự gửi. Không cần mở thư mục Windows."
        )
        sas_hint.setWordWrap(True)
        hint(sas_hint)
        sas_layout.addWidget(sas_hint)
        self.sas_status = QLabel("SAS Map Editor: chưa mở")
        hint(self.sas_status)
        sas_layout.addWidget(self.sas_status)
        map_layout.addWidget(sas_box)

        self.slam_status = QLabel("SLAM: đang tắt")
        self._set_status_label(self.slam_status, "SLAM: đang tắt", "#5d1f1f")
        map_layout.addWidget(self.slam_status)
        left.addWidget(map_box)

        # ADR-140: không còn mục AMCL riêng — ô chọn bản đồ (giữ nguyên danh sách) đặt trong mục Nav2; Bật Nav2 tự bật AMCL.
        loc_layout = QVBoxLayout()
        map_select_row = QHBoxLayout()
        map_select_row.addWidget(QLabel("Bản đồ điều hướng:"))
        self.map_combo = QComboBox()
        self.map_combo.currentIndexChanged.connect(self._sync_map_selection)
        # Alias tương thích ngược cho code cũ
        self.amcl_map_combo = self.map_combo
        self.nav_map_combo = self.map_combo
        map_select_row.addWidget(self.map_combo, 1)
        refresh_maps = QPushButton("Tải lại")
        refresh_maps.clicked.connect(self.refresh_saved_maps)
        map_select_row.addWidget(refresh_maps)
        delete_map_btn = QPushButton("Xóa map")
        delete_map_btn.clicked.connect(lambda: self.delete_selected_map(self.map_combo))
        map_select_row.addWidget(delete_map_btn)
        loc_layout.addLayout(map_select_row)
        self.map_selection_status = QLabel("Chưa chọn bản đồ.")
        self.map_selection_status.setWordWrap(True)
        hint(self.map_selection_status)
        loc_layout.addWidget(self.map_selection_status)

        loc_hint = QLabel(
            "Bật Nav2 tự nạp AMCL với bản đồ đã chọn; Tắt Nav2 tắt cả AMCL. "
            "Nếu robot không ở vị trí đã lưu, nhập x,y,θ hoặc dùng 2D Pose Estimate trong RViz Nav2 (frame map)."
        )
        loc_hint.setWordWrap(True)
        hint(loc_hint)
        loc_layout.addWidget(loc_hint)
        self.amcl_status = QLabel("AMCL: đang tắt")
        self._set_status_label(self.amcl_status, "AMCL: đang tắt", "#5d1f1f")
        loc_layout.addWidget(self.amcl_status)

        nav_box = QGroupBox("2) NAV2 — bản đồ, định vị (AMCL tự bật) && tự hành tới đích")
        nav_layout = QVBoxLayout(nav_box)
        nav_layout.addLayout(loc_layout)
        nav_row = QHBoxLayout()
        nav_start = QPushButton("Bật Nav2 (tự bật AMCL)")
        set_role(nav_start, "warning")
        nav_start.clicked.connect(self.start_nav2)
        nav_stop = QPushButton("Tắt Nav2 + AMCL")
        nav_stop.clicked.connect(self.stop_nav2)
        nav_row.addWidget(nav_start, 2)
        nav_row.addWidget(nav_stop, 1)
        nav_layout.addLayout(nav_row)
        costmap_visibility_row = QHBoxLayout()
        self.costmap_show_button = QPushButton("Bật costmap trong RViz")
        self.costmap_show_button.clicked.connect(
            lambda: self.toggle_costmap_visibility(True)
        )
        self.costmap_hide_button = QPushButton("Tắt costmap trong RViz")
        self.costmap_hide_button.clicked.connect(
            lambda: self.toggle_costmap_visibility(False)
        )
        for button in (self.costmap_show_button, self.costmap_hide_button):
            button.setToolTip(
                "Chỉ bật/tắt lớp costmap đang vẽ trong cửa sổ RViz dùng chung; "
                "Nav2 vẫn dùng obstacle layer để tránh vật cản."
            )
            costmap_visibility_row.addWidget(button)
        nav_layout.addLayout(costmap_visibility_row)
        # ADR-131: one operator speed control.  The old "Tốc độ chung" slider
        # multiplied the PWM cap by a second factor, making the actual speed
        # hard to reason about.  Keep the legacy widget at 100% for code
        # compatibility but do not show it; the PWM slider is the single
        # speed-envelope control.
        self.nav_speed_slider = QSlider(Qt.Horizontal)
        self.nav_speed_slider.setRange(30, 100)
        self.nav_speed_slider.setValue(100)
        self.nav_speed_slider.hide()
        self.nav_speed_value = QLabel("100%")
        self.nav_speed_value.hide()
        pwm_row = QHBoxLayout()
        pwm_row.addWidget(QLabel("Tốc độ tối đa Nav2 (PWM)"))
        self.nav_pwm_slider = QSlider(Qt.Horizontal)
        # ADR-039: trần PWM riêng của Nav2, 100 (≈ 30 rpm) – 200 (≈ 60 rpm, trần thật của firmware).
        self.nav_pwm_slider.setRange(NAV_PWM_OPERATIONAL_MIN, MANUAL_PWM_MAX)
        self.nav_pwm_slider.setValue(MANUAL_PWM_MAX)
        self.nav_pwm_slider.setTickInterval(10)
        self.nav_pwm_slider.setTickPosition(QSlider.TicksBelow)
        self.nav_pwm_value = QLabel("200/200 ≈ 60 rpm")
        self.nav_pwm_value.setMinimumWidth(170)
        self.nav_pwm_slider.setToolTip(
            "Một thanh duy nhất cho tốc độ Nav2. PWM 200 = 100% dải tốc độ "
            "(≈60 rpm, ≈0.25 m/s); PWM 150 = 75% (≈45 rpm, ≈0.188 m/s); "
            "PWM 100 = 50% (≈30 rpm, ≈0.125 m/s). Đây là trần vận tốc, không "
            "phải ga cố định: Nav2 tự giảm khi cua, gần vật cản hoặc gần đích. "
            "Trong closed-loop PWM thực tế có thể vượt số hiển thị để đạt RPM."
        )
        self.nav_pwm_slider.valueChanged.connect(self.on_nav_pwm_changed)
        pwm_row.addWidget(self.nav_pwm_slider, 1)
        pwm_row.addWidget(self.nav_pwm_value)
        nav_layout.addLayout(pwm_row)
        # Các giới hạn vẫn đọc từ robot.yaml để không đổi an toàn/runtime, nhưng
        # không còn cho chỉnh trong tab điều hướng: tránh xung đột với Nav2.
        self.nav_speed_xy = self.make_float(0.01, 0.25, 0.25, 2, " m/s")
        self.nav_speed_lateral = self.make_float(0.01, 0.18, 0.18, 2, " m/s")
        self.nav_speed_rotation = self.make_float(0.05, 1.10, 1.10, 2, " rad/s")
        for field in (self.nav_speed_xy, self.nav_speed_lateral, self.nav_speed_rotation):
            field.hide()
        self.nav_speed_effective = QLabel()
        self.nav_speed_effective.setStyleSheet(f"font-weight:600; color:{ui_theme.ACCENT}")
        nav_layout.addWidget(self.nav_speed_effective)
        self.update_nav_speed_summary()
        speed_hint = QLabel(
            "Tốc độ và PWM ở đây chỉ áp cho Nav2. Giới hạn chi tiết được giữ trong "
            "robot.yaml; chỉnh file cấu hình rồi khởi động lại Nav2 (tab SLAM & Nav2 đã bỏ, costmap chỉnh trong SAS Map Editor)."
        )
        speed_hint.setWordWrap(True)
        hint(speed_hint)
        nav_layout.addWidget(speed_hint)
        goal_row = QHBoxLayout()
        self.goal_x = self.make_float(-50.0, 50.0, 0.0, 2, " m")
        self.goal_y = self.make_float(-50.0, 50.0, 0.0, 2, " m")
        self.goal_theta = self.make_float(-3.15, 3.15, 0.0, 2, " rad")
        goal_row.addWidget(QLabel("x"))
        goal_row.addWidget(self.goal_x)
        goal_row.addWidget(QLabel("y"))
        goal_row.addWidget(self.goal_y)
        goal_row.addWidget(QLabel("θ"))
        goal_row.addWidget(self.goal_theta)
        nav_layout.addLayout(goal_row)
        goal_buttons = QHBoxLayout()
        send_goal = QPushButton("ĐI TỚI ĐÍCH")
        set_role(send_goal, "primary")
        send_goal.clicked.connect(self.send_goal)
        cancel_goal = QPushButton("Huỷ đích")
        cancel_goal.clicked.connect(self.ros.cancel_navigation)
        init_pose = QPushButton("Đặt vị trí đầu (AMCL)")
        init_pose.clicked.connect(self.send_initial_pose)
        goal_buttons.addWidget(send_goal, 2)
        goal_buttons.addWidget(cancel_goal, 1)
        goal_buttons.addWidget(init_pose, 2)
        nav_layout.addLayout(goal_buttons)
        open_nav_rviz = QPushButton("Dùng RViz hiện tại cho Nav2")
        open_nav_rviz.clicked.connect(self.open_nav2_rviz)
        nav_layout.addWidget(open_nav_rviz)
        self.nav_status = QLabel("Nav2: đang tắt")
        self._set_status_label(self.nav_status, "Nav2: đang tắt", "#5d1f1f")
        nav_layout.addWidget(self.nav_status)
        # Khởi động chọn đúng map đã lưu gần nhất, không để `_preclean` thắng (2026-11-25).
        self.refresh_saved_maps(self._preferred_saved_map_path(), exact=True)
        self.nav_speed_slider.setValue(100)
        self.ros.set_nav_speed_scale(100)
        self.ros.set_nav_pwm_limit(self.nav_pwm_slider.value())
        self.on_nav_motion_limits_changed()
        right = QVBoxLayout()
        # Keep the full Nav2 control and route editor in the right column.
        # The left column then holds mapping/localization and operator help;
        # this uses the otherwise empty right side and gives the route table
        # enough width to remain readable at the dashboard's tiled size.
        right.addWidget(nav_box, 1)

        gamepad_box = QGroupBox("Tay cầm — DualShock 4 (\"Wireless Controller\")")
        gamepad_layout = QVBoxLayout(gamepad_box)
        # Hai đường tay cầm, chọn MỘT:
        #   1) Windows -> UDP -> WSL2 (Bluetooth hoặc USB/Type-C cắm ở Windows)
        #   2) joy_node trực tiếp trong Ubuntu qua USB/Type-C (native Ubuntu,
        #      hoặc WSL2 sau khi usbipd attach thiết bị).
        self.wsl_udp_button = QPushButton("Tay cầm Windows → WSL2 (Bluetooth/USB qua UDP)")
        set_role(self.wsl_udp_button, "primary")
        self.wsl_udp_button.clicked.connect(self.start_windows_gamepad_udp)
        self.wsl_udp_button.setToolTip(
            "Dùng khi tay cầm kết nối với Windows (Bluetooth hoặc cáp USB/Type-C). "
            "Windows (joy_win_sender.py) gửi UDP -> cầu UDP trong WSL2 -> /joy."
        )
        gamepad_layout.addWidget(self.wsl_udp_button)

        self.usb_joy_button = QPushButton("Tay cầm USB/Type-C → joy_node trực tiếp")
        set_role(self.usb_joy_button, "success")
        self.usb_joy_button.clicked.connect(self.start_usb_gamepad)
        self.usb_joy_button.setToolTip(
            "Dùng khi Ubuntu thấy tay cầm như /dev/input/js0 (Ubuntu native, hoặc "
            "WSL2 đã usbipd attach). Bấm để chạy joy_node trực tiếp, không qua UDP."
        )
        gamepad_layout.addWidget(self.usb_joy_button)

        l1_map_row = QHBoxLayout()
        l1_map_row.addWidget(QLabel("Bit WinMM của L1:"))
        self.windows_l1_bit = QSpinBox()
        self.windows_l1_bit.setRange(0, 13)
        self.windows_l1_bit.setValue(max(0, min(13, int(os.environ.get("MECANUM_WINDOWS_L1_BIT", "4")))))
        self.windows_l1_bit.setToolTip(
            "Chỉ dùng cho tay cầm Windows qua UDP. Xem log joy_udp_bridge: "
            "WinMM buttons=[...], rồi chọn số bit xuất hiện khi nhấn riêng L1."
        )
        l1_map_row.addWidget(self.windows_l1_bit)
        apply_l1_map = QPushButton("Áp dụng ánh xạ L1")
        apply_l1_map.clicked.connect(self.apply_windows_l1_mapping)
        l1_map_row.addWidget(apply_l1_map)
        gamepad_layout.addLayout(l1_map_row)

        gamepad_hint = QLabel(
            "CẦN TRÁI = mecanum 360°: lên/xuống = tiến/lùi, ngang = đi ngang, "
            "đẩy chéo = đi chéo 4 hướng. CẦN PHẢI = robot bánh cao su thông thường, "
            "chỉ 4 hướng: lên/xuống = tiến/lùi, ngang = quay trái/phải (không đi ngang). "
            "Giữ L1 để chạy; L1 + R2 = quay tại chỗ sang phải, L1 + L2 = quay sang trái; "
            "R1 = tăng tốc ×1.6. Cắm USB/Type-C thì bấm nút joy_node trực tiếp; nếu cắm "
            "ở Windows thì dùng nút cầu UDP."
        )
        gamepad_hint.setWordWrap(True)
        hint(gamepad_hint)
        gamepad_layout.addWidget(gamepad_hint)
        self.gamepad_status = QLabel("Tay cầm: chưa kết nối")
        self._set_status_label(self.gamepad_status, "Tay cầm: chưa kết nối", "#5d1f1f")
        gamepad_layout.addWidget(self.gamepad_status)
        left.addWidget(gamepad_box)

        flow_box = QGroupBox("Quy trình đề xuất")
        flow_layout = QVBoxLayout(flow_box)
        steps = QLabel(
            "1. Bật SLAM, lái robot quanh nhà cho tới khi bản đồ kín.\n"
            "2. Nhập tên rồi bấm LƯU BẢN ĐỒ.\n"
            "3. Tắt SLAM, chọn bản đồ vừa lưu ở mục Nav2, đặt vị trí đầu.\n"
            "4. Bật Nav2, nhập toạ độ đích rồi bấm ĐI TỚI ĐÍCH."
        )
        steps.setWordWrap(True)
        flow_layout.addWidget(steps)
        left.addWidget(flow_box)
        left.addStretch()
        right.addStretch()

        left_scroll = QScrollArea()
        left_scroll.setObjectName("sas_nav_left_scroll")
        left_scroll.setWidgetResizable(True)
        left_scroll.setFrameShape(QFrame.NoFrame)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll.setWidget(left_widget)
        layout.addWidget(left_scroll, 1)
        layout.addLayout(right, 1)
        return page

    def start_slam(self) -> None:
        if self.free_drive_mode:
            QMessageBox.information(
                self, "Free-drive",
                "Chế độ --free không chạy SLAM/AMCL/Nav2. "
                "Hãy khởi động lại không có --free nếu muốn lập bản đồ.",
            )
            return
        if self._launch_alive("slam"):
            self.statusBar().showMessage("SLAM đang chạy.", 4000)
            return
        status = self.latest_gateway_status
        slam_scan_age = status.get("slam_scan_age_s") if status else None
        try:
            slam_scan_fresh = (
                slam_scan_age is not None
                and math.isfinite(float(slam_scan_age))
                and 0.0 <= float(slam_scan_age) < 0.75
            )
        except (TypeError, ValueError):
            slam_scan_fresh = False
        if not status or (
            not status.get("controller_alive")
            or not status.get("esp32_connected")
            or not status.get("stm32_connected")
            or status.get("encoder_odometry_stale")
            or not status.get("encoder_timing_valid", True)
            or status.get("imu_age_s") is None
            or float(status.get("imu_age_s", 999.0)) >= 0.5
            or not slam_scan_fresh
        ):
            QMessageBox.warning(
                self,
                "Cảm biến hoặc TF chưa sẵn sàng cho SLAM",
                "Chưa bật SLAM vì cần controller, encoder ESP32, STM32 và IMU còn mới, "
                "đồng thời phải có scan LiDAR đã qua kiểm tra TF và được phát lên /scan/local. "
                "Hãy chờ các trạng thái ổn định rồi thử lại.",
            )
            return
        resume_base = self.slam_resume_combo.currentData() if hasattr(self, "slam_resume_combo") else ""
        launch_args = []
        if resume_base:
            base = Path(resume_base)
            if not base.with_suffix(".posegraph").is_file() or not base.with_suffix(".data").is_file():
                QMessageBox.warning(
                    self,
                    "Thiếu dữ liệu pose graph",
                    "Không tìm thấy đủ cặp .posegraph và .data để tiếp tục SLAM. "
                    "Bản đồ YAML/PGM chỉ dùng cho AMCL/Nav2; hãy chọn bản đồ có pose graph.",
                )
                return
            # ADR-048: SLAM phải biết robot đang ở ĐÂU trên map cũ, không thì map mới chồng lệch lên map cũ.
            start, source = self._pose_on_saved_map(base)
            if start is None:
                QMessageBox.warning(
                    self, "Chưa biết robot đang ở đâu trên map cũ",
                    f"Để tiếp tục '{base.name}' cần vị trí robot trên map đó:\n"
                    "1) chọn map này ở mục Nav2 ⇒ Bật Nav2 (tự bật AMCL) ⇒ đặt 2D Pose Estimate đúng chỗ robot đứng;\n"
                    "2) rồi bấm lại Bắt đầu lập bản đồ (tiếp tục).\nHoặc chọn '-- Bản đồ mới --'.")
                return
            answer = QMessageBox.question(
                self, "Tiếp tục bản đồ cũ?",
                f"SLAM nạp pose graph '{base.name}' và bắt đầu tại ({start[0]:.2f}, {start[1]:.2f}, "
                f"{math.degrees(start[2]):.0f}°) — {source}.\nĐúng chỗ robot đang đứng?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes:
                return
            launch_args = [f"map_file_name:={base}", f"map_start_pose:={start[0]:.3f},{start[1]:.3f},{start[2]:.4f}"]
        # SLAM and AMCL both publish map -> odom; they must never overlap.
        self.set_mode("STOP")
        self.stop_nav2()
        self.stop_amcl()
        self.map_pose_received = False
        self.latest_map_pose = None
        self.map_pose_last_received = 0.0
        # A slam_toolbox left alive from a crashed earlier session keeps
        # publishing a stale map -> odom from its old internal state; when a
        # fresh instance starts the two fight over /map and TF and the map
        # gets pushed off the odom grid.  Kill any orphan first.
        self._kill_orphan_slam_toolbox()
        # Clear any latched Nav2 visual costmap snapshot before the mapping
        # RViz window switches to map frame; otherwise old cost cells can sit
        # on top of the newly updated SLAM occupancy map.
        self.ros.set_rviz_costmap_visibility(False)
        # Keep the live EKF pose and heading when switching from odom-only
        # display to SLAM. Resetting to (0, 0, 90 deg) here caused an artificial
        # yaw/pose jump just as slam_toolbox began matching scans. The operator
        # can still use the explicit odometry-origin reset control when needed.
        try:
            self.slam_encoder_gap_count_baseline = int(
                (self.latest_gateway_status or {}).get("encoder_motion_gap_count", 0)
            )
        except (TypeError, ValueError):
            self.slam_encoder_gap_count_baseline = 0
        self._start_launch("slam", "slam.launch.py", launch_args)
        self.ros.set_mapping_speed_cap(MAPPING_PWM_CAP)   # ADR-050: lái chậm khi vẽ map ⇒ không nhòe/chồng
        self._start_octomap_with_slam()
        self.ros.set_rviz_frame_mode("map")
        self.slam_odometry_degraded = False
        if resume_base:
            label = Path(resume_base).name
            self._set_status_label(self.slam_status, f"SLAM: đang tiếp tục ({label})", "#1b5e20")
            self.statusBar().showMessage(
                f"Đang tiếp tục pose graph {label} từ vị trí robot trên map. Lái chậm khi vẽ map (trần PWM {MAPPING_PWM_CAP}).", 7000
            )
        else:
            self._set_status_label(self.slam_status, "SLAM: đang chạy (lập bản đồ mới)", "#1b5e20")
            self.statusBar().showMessage(f"Đã bật SLAM Toolbox để lập bản đồ mới. Lái chậm khi vẽ map (trần PWM {MAPPING_PWM_CAP}).", 7000)

    def _kill_orphan_slam_toolbox(self) -> None:
        """Kill slam_toolbox processes that this dashboard does not own.

        A slam_toolbox node orphaned by a crashed ros2 launch keeps running
        (reparented to init) and keeps publishing /map + map -> odom.  Starting
        a second instance alongside it gives RViz two conflicting transforms
        and pushes the map/robot off the grid.  Any slam_toolbox whose process
        group is not one of our live nav launch trees is an orphan.
        """
        own_groups = set()
        for proc in self.nav_processes.values():
            try:
                own_groups.add(os.getpgid(proc.pid))
            except (ProcessLookupError, PermissionError):
                pass
        own_groups.add(os.getpgrp())
        victims = []
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            try:
                cmdline = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            if "slam_toolbox_node" not in cmdline:
                continue
            try:
                pgid = os.getpgid(pid)
            except (ProcessLookupError, PermissionError):
                continue
            if pgid in own_groups:
                continue
            victims.append(pid)
        if not victims:
            return
        for pid in victims:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        time.sleep(0.3)
        for pid in victims:
            if Path(f"/proc/{pid}").exists():
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        print(f"[dashboard] Đã dọn {len(victims)} slam_toolbox mồ côi (tránh trùng map→odom): {victims}",
              flush=True)

    def _pose_on_saved_map(self, base: Path):
        """Pose robot trên map ``base``: AMCL đang định vị đúng map đó ⇒ pose hiện tại; không ⇒ vị trí đặt robot đã lưu (ADR-042)."""
        from . import start_pose_store
        loc = getattr(self, "localization_map", None)
        pose = getattr(self, "latest_map_pose", None)
        if (loc and start_pose_store.map_key(loc) == start_pose_store.map_key(base.name) and pose is not None
                and len(pose) >= 3):
            return (float(pose[0]), float(pose[1]), float(pose[2])), "vị trí AMCL hiện tại"
        saved = start_pose_store.load(base.name)
        if saved:
            return (float(saved["x"]), float(saved["y"]), float(saved["yaw"])), f"vị trí đặt robot đã lưu ({saved.get('source', '')})"
        return None, ""

    def finish_slam_after_save(self, message: str) -> None:
        """2026-11-20: lưu map xong ⇒ dừng SLAM (RViz SLAM đóng, cửa sổ RViz ban đầu mở lại); map mới đã chọn sẵn cho AMCL + Nav2."""
        if self._launch_alive("slam"):
            self.stop_slam()
        self.statusBar().showMessage(
            f"{message}. Đã dừng SLAM; map mới đã chọn sẵn cho AMCL và Nav2 — bấm 'Bật Nav2' để RViz hiện map đã lưu.", 12000)

    def stop_slam(self) -> None:
        if self.mode != "STOP" or self._launch_alive("navigation"):
            self.set_mode("STOP")
        self._stop_launch("slam")
        self.ros.set_mapping_speed_cap(None)
        self._stop_launch("octomap")
        if not self._launch_alive("localization"):
            self.map_pose_received = False
        self._sync_rviz_frame_mode()
        self._set_status_label(self.slam_status, "SLAM: đang tắt", "#5d1f1f")
        self.statusBar().showMessage("Đã dừng SLAM.", 5000)

    def start_amcl(self) -> None:
        if self.free_drive_mode:
            QMessageBox.information(
                self, "Free-drive",
                "Chế độ --free chỉ lái tay, không chạy AMCL. "
                "Khởi động lại không có --free nếu muốn định vị/Nav2.",
            )
            return
        selected_map = self.amcl_map_combo.currentData()
        map_file = Path(selected_map) if selected_map else None
        if map_file is None or not map_file.is_file():
            QMessageBox.warning(
                self, "Chưa có bản đồ",
                "Hãy chọn bản đồ đã lưu (hoặc lập bản đồ rồi bấm LƯU và Tải lại).",
            )
            return
        selected_map_path = str(map_file.resolve())
        if (
            self._launch_alive("localization")
            and getattr(self, "localization_map", None) == selected_map_path
        ):
            self.statusBar().showMessage(
                f"AMCL đã chạy với đúng bản đồ {map_file.name}; không khởi động trùng node.",
                6000,
            )
            return
        # Localization startup/restart is done stationary and with Nav2 off.
        self.set_mode("STOP")
        self.stop_nav2()
        self.stop_slam()
        self.map_pose_received = False
        self.latest_map_pose = None
        self.map_pose_last_received = 0.0
        self._start_launch("localization", "localization.launch.py", [f"map:={map_file}"])
        self.localization_map = selected_map_path
        # ADR-088: đặt timer NGAY sau launch, trước octomap/UI. ADR-087 đặt sau
        # _start_octomap_view(); nếu bước đó lỗi thì fallback không bao giờ chạy.
        # ADR-147: 20/40 s (was 5/15 s). At 5 s lifecycle_manager_localization had not even started
        # bringup on a loaded laptop, and both sent configure to map_server -> change_state timeout.
        QTimer.singleShot(
            20000,
            lambda selected=str(map_file.resolve()): self._check_localization_health(selected),
        )
        QTimer.singleShot(
            40000,
            lambda selected=str(map_file.resolve()): self._check_localization_health(selected),
        )
        self.ros.set_rviz_frame_mode("map_static")
        self._start_octomap_view(selected_map_path)
        # Show the normalized map immediately (before Nav2 / before map->odom)
        # so the operator can create destinations first.
        self.load_overview_map(selected_map_path)
        self.load_overview_destinations(selected_map_path)
        if hasattr(self, "route_map_view"):
            self.route_map_view.show()
            self.route_map_view.update()
        self._refresh_normalized_map_visibility()
        # AMCL's YAML initial pose is configured, but several Humble launches
        # in the field remained active without map->odom until an operator
        # sent /initialpose. Retry once after lifecycle bringup if no map pose
        # has arrived; this uses the same known staging pose as nav2_params.
        QTimer.singleShot(
            2500,
            lambda selected=str(map_file.resolve()): self._apply_saved_start_pose(selected),
        )
        self._set_status_label(self.amcl_status, f"AMCL: đang chạy ({map_file.name})", "#4a148c")
        self.statusBar().showMessage(
            "Đã bật AMCL với pose khởi đầu mặc định đã lưu. Nếu robot đặt chỗ khác, cập nhật bằng 'Đặt vị trí đầu (AMCL)' hoặc 2D Pose Estimate.",
            7000,
        )

    def _check_localization_health(self, selected_map: str) -> None:
        """ADR-088: khởi động fallback localization trong thread nền.

        Không gọi `ros2 lifecycle` trên UI thread; mọi cảnh báo/nhãn được cập
        nhật ở `_on_lifecycle_recovery_done()` khi worker kết thúc.
        """
        if (not self._launch_alive("localization")
                or getattr(self, "localization_map", None) != selected_map):
            return
        self._run_lifecycle_recovery_async(
            "localization", LOCALIZATION_LIFECYCLE_NODES, selected_map
        )

    def _apply_saved_start_pose(self, selected_map: str) -> None:
        """ADR-042: map này đã có vị trí đặt robot lần trước (2D Pose Estimate) ⇒ khởi tạo AMCL tại đó; không có ⇒ pose cấu hình."""
        from . import start_pose_store
        saved = start_pose_store.load(selected_map)
        if saved is None or not self._launch_alive("localization") or getattr(self, "localization_map", None) != selected_map:
            self._ensure_amcl_initial_pose(selected_map, 1)
            return
        self.ros.send_initial_pose(float(saved["x"]), float(saved["y"]), float(saved["yaw"]))
        self.statusBar().showMessage(
            f"AMCL khởi tạo tại vị trí đặt robot lần trước ({saved['x']:.2f}, {saved['y']:.2f}, "
            f"{math.degrees(float(saved['yaw'])):.0f}°, {saved.get('source', '')}). Đặt chỗ khác ⇒ dùng 2D Pose Estimate.", 10000)

    def _ensure_amcl_initial_pose(self, selected_map: str, attempt: int = 1) -> None:
        if (
            self.map_pose_received
            or not self._launch_alive("localization")
            or getattr(self, "localization_map", None) != selected_map
        ):
            return
        try:
            params_path = Path(get_package_share_directory("mecanum_robot")) / "config" / "nav2_params.yaml"
            with params_path.open("r", encoding="utf-8") as stream:
                amcl = (yaml.safe_load(stream) or {}).get("amcl", {}).get("ros__parameters", {})
            pose = amcl.get("initial_pose", {})
            x, y, yaw = float(pose["x"]), float(pose["y"]), float(pose["yaw"])
            self.ros.send_initial_pose(x, y, yaw)
            if attempt == 1:
                self.statusBar().showMessage(
                    "Đang khởi tạo AMCL bằng pose staging đã cấu hình; chờ TF map→odom.",
                    9000,
                )
            # /initialpose is volatile. If DDS discovery was not ready for the
            # first publication, resend briefly while AMCL is still unlocalized.
            # Keep Nav2 gated until a live map-frame pose is actually observed.
            if attempt < 4 and not self.map_pose_received:
                QTimer.singleShot(
                    2500,
                    lambda selected=selected_map, next_attempt=attempt + 1:
                    self._ensure_amcl_initial_pose(selected, next_attempt),
                )
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            self.statusBar().showMessage(f"Không nạp được pose khởi tạo AMCL: {exc}", 9000)

    def stop_amcl(self) -> None:
        if self.mode != "STOP" or self._launch_alive("navigation"):
            self.set_mode("STOP")
        self._stop_launch("localization")
        self._stop_launch("octomap_view")
        if not self._launch_alive("slam"):
            self.map_pose_received = False
        self._sync_rviz_frame_mode()
        self.localization_map = None
        self._refresh_normalized_map_visibility()
        self._set_status_label(self.amcl_status, "AMCL: đang tắt", "#5d1f1f")

    def start_nav2(self) -> None:
        if self.free_drive_mode:
            QMessageBox.information(
                self, "Free-drive",
                "Chế độ --free không chạy Nav2. Hãy dùng ĐIỀU KHIỂN/gamepad "
                "để lái tự do; khởi động lại không có --free nếu muốn Nav2.",
            )
            return
        if not self._launch_alive("slam"):
            # ADR-140: không còn nút AMCL riêng — Bật Nav2 tự (nạp lại) AMCL với bản đồ đã chọn rồi mới khởi Nav2.
            selected_map = self.nav_map_combo.currentData()
            if not selected_map or not Path(selected_map).is_file():
                QMessageBox.warning(self, "Chưa chọn bản đồ", "Chọn bản đồ đã lưu trước khi bật Nav2.")
                return
            want = str(Path(selected_map).resolve())
            if not (self._launch_alive("localization") and getattr(self, "localization_map", None) == want):
                if getattr(self, "_nav_amcl_wait", None):
                    self.statusBar().showMessage("Đang bật AMCL cho Nav2, vui lòng chờ…", 5000)
                    return
                self.start_amcl()
                if not self._launch_alive("localization"):
                    return                                   # start_amcl đã báo lỗi
                self._nav_amcl_wait = {"path": want, "tries": 0}
                self._set_status_label(self.nav_status, "Nav2: đang chờ AMCL…", "#e65100")
                self.statusBar().showMessage(f"Đang bật AMCL với {Path(want).name}, rồi tự bật Nav2…", 15000)
                QTimer.singleShot(1500, self._nav2_after_amcl_ready)
                return
        if not self._has_fresh_nav_scan():
            QMessageBox.warning(
                self,
                "LiDAR hoặc TF chưa sẵn sàng",
                self._nav_scan_diagnostic(),
            )
            return
        if self._launch_alive("navigation") and self.mode == "NAV":
            self.statusBar().showMessage("Nav2 đã chạy; giữ nguyên phiên hiện tại để tránh khởi động chồng.", 5000)
            return
        # Taking a navigation request is an explicit handoff: stop AUTO or
        # MANUAL before waiting for localization or launching Nav2.
        if self.mode != "STOP":
            self.set_mode("STOP")
        if not self._has_fresh_map_pose():
            # AMCL can accept RViz's initial pose before its next scan/TF
            # publication reaches this Qt dashboard. Don't turn that brief
            # callback delay into a false localization failure; wait for the
            # live map-frame pose, then continue the same button request.
            if self.nav2_pose_wait_deadline is None:
                self.nav2_pose_wait_deadline = time.monotonic() + 8.0
                retried_pose = self.ros.resend_latest_initial_pose()
                if retried_pose:
                    self.statusBar().showMessage(
                        "Đã gửi lại pose vừa chọn cho AMCL theo timestamp TF mới nhất; "
                        "đang chờ xác nhận map→odom…",
                        9000,
                    )
                else:
                    self.statusBar().showMessage(
                        "Đang chờ AMCL xác nhận pose map qua /amcl_pose hoặc TF map→odom…",
                        9000,
                    )
                QTimer.singleShot(250, self._continue_nav2_after_pose_wait)
            return
        self.nav2_pose_wait_deadline = None
        self._start_launch("navigation", "navigation.launch.py")
        self.navigation_started_at = time.monotonic()
        self._navigation_recovery_attempts = 0
        self._navigation_recovery_failed = []
        self.nav2_action_ready = False
        # Nav2 configure can take ~20 s on this laptop (costmap/voxel plugins),
        # while the lifecycle manager starts after 3 s. The old 6 s/15 s probes
        # called change_state while the manager was still configuring, which
        # caused smoother_server/collision_monitor service timeouts and left
        # controller_server inactive. Give the manager a full startup window
        # before the first dashboard recovery probe.
        # ADR-128: controller/costmap configure can take ~20 s on this laptop.
        # Do not call change_state until the manager has had a full window;
        # otherwise the dashboard activates a node while it is still being
        # configured and leaves controller_server inactive.
        # ADR-148: retries spaced past the longest recovery pass (≤ 90 s).
        for delay_ms in NAVIGATION_RECOVERY_DELAYS_MS:
            QTimer.singleShot(delay_ms, self._check_navigation_health)
        self._refresh_normalized_map_visibility()
        self.set_mode("NAV")
        self._set_status_label(self.nav_status, "Nav2: đang chạy", "#e65100")
        self.statusBar().showMessage("Đã bật Nav2 — robot ở chế độ ĐIỀU HƯỚNG.", 6000)

    def _nav2_after_amcl_ready(self) -> None:
        """ADR-140: chờ AMCL (vừa tự bật) chạy đúng bản đồ + scan tươi (tối đa ~15 s) rồi tiếp tục ``start_nav2`` (giữ mọi kiểm tra)."""
        wait = getattr(self, "_nav_amcl_wait", None)
        if not wait:
            return
        wait["tries"] += 1
        if not self._launch_alive("localization") or getattr(self, "localization_map", None) != wait["path"]:
            self._nav_amcl_wait = None
            self._set_status_label(self.nav_status, "Nav2: đang tắt", "#5d1f1f")
            self.statusBar().showMessage("AMCL đã dừng hoặc đổi bản đồ — hủy bật Nav2.", 8000)
            return
        if self._has_fresh_nav_scan():
            self._nav_amcl_wait = None
            self.start_nav2()
            return
        if wait["tries"] >= 14:
            self._nav_amcl_wait = None
            self._set_status_label(self.nav_status, "Nav2: đang tắt", "#5d1f1f")
            QMessageBox.warning(self, "LiDAR hoặc TF chưa sẵn sàng",
                                "AMCL đã bật nhưng sau 15 s vẫn chưa có scan hợp lệ.\n\n" + self._nav_scan_diagnostic())
            return
        QTimer.singleShot(1000, self._nav2_after_amcl_ready)

    def _continue_nav2_after_pose_wait(self) -> None:
        """Wait briefly for AMCL/SLAM map pose after the operator starts Nav2."""
        deadline = self.nav2_pose_wait_deadline
        if deadline is None:
            return
        if not (self._launch_alive("localization") or self._launch_alive("slam")):
            self.nav2_pose_wait_deadline = None
            self.statusBar().showMessage(
                "Đã hủy chờ pose: AMCL/SLAM đã dừng.", 6000
            )
            return
        if self._has_fresh_map_pose():
            self.nav2_pose_wait_deadline = None
            self.start_nav2()
            return
        if time.monotonic() < deadline:
            QTimer.singleShot(250, self._continue_nav2_after_pose_wait)
            return
        self.nav2_pose_wait_deadline = None
        QMessageBox.warning(
            self,
            "Chưa nhận được pose AMCL trên map",
            "Đã chờ 8 giây nhưng dashboard chưa nhận pose mới trong frame map. "
            "Nav2 chưa khởi chạy để tránh lập kế hoạch từ vị trí không xác nhận được.\n\n"
            "Kiểm tra AMCL còn nhận /scan và đang phát /amcl_pose cùng TF map→odom; "
            "sau đó đặt lại 2D Pose Estimate và bấm bật Nav2 lần nữa.",
        )

    def _stop_nav2_process(self) -> None:
        self.nav2_pose_wait_deadline = None
        self.ros.cancel_navigation()
        self._stop_launch("navigation")
        self.nav2_action_ready = False
        self._refresh_normalized_map_visibility()
        self._set_status_label(self.nav_status, "Nav2: đang tắt", "#5d1f1f")

    def stop_nav2(self) -> None:
        if getattr(self, "motion_test_active", False):
            self.stop_motion_test(message="Đã dừng kiểm thử vì Nav2 đang tắt.")
        if getattr(self, "delivery_loop_active", False):
            self.stop_delivery_loop()
        self._nav_amcl_wait = None
        if self.mode == "NAV":
            self.set_mode("STOP")
        else:
            self._stop_nav2_process()
        # ADR-140: Tắt Nav2 tắt cả AMCL (không đụng SLAM).
        if self._launch_alive("localization"):
            self.stop_amcl()

    def update_nav_goal_active(self, active: bool) -> None:
        """Claim NAV ownership for any active Nav2 goal seen on the ROS graph."""
        if not active or self.mode == "NAV":
            return
        self.set_mode("NAV")
        self.statusBar().showMessage(
            "Phát hiện goal Nav2 đang chạy; đã chuyển sang NAV và khóa tay cầm.",
            8000,
        )

    def toggle_costmap_visibility(self, visible: bool) -> None:
        if getattr(self, "_costmap_visibility_requested", None) is not None:
            return
        self.ros.set_rviz_costmap_visibility(visible)
        self._costmap_visibility_requested = visible
        self.costmap_show_button.setEnabled(False)
        self.costmap_hide_button.setEnabled(False)
        self.statusBar().showMessage(
            f"Đang chờ xác nhận {'hiện' if visible else 'ẩn'} costmap từ controller…"
        )
        QTimer.singleShot(2500, self._check_costmap_visibility_timeout)

    def on_rviz_costmap_visibility_status(self, visible: bool) -> None:
        self._costmap_visibility_requested = None
        self.costmap_show_button.setEnabled(True)
        self.costmap_hide_button.setEnabled(True)
        if visible:
            self.statusBar().showMessage(
                "Controller đã xác nhận hiển thị costmap toàn cục/cục bộ trong RViz.", 7000
            )
        else:
            self.statusBar().showMessage(
                "Controller đã xác nhận ẩn costmap; Nav2 vẫn dùng costmap để điều hướng.", 7000
            )

    def _check_costmap_visibility_timeout(self) -> None:
        requested = getattr(self, "_costmap_visibility_requested", None)
        if requested is None:
            return
        self._costmap_visibility_requested = None
        self.costmap_show_button.setEnabled(True)
        self.costmap_hide_button.setEnabled(True)
        self.statusBar().showMessage(
            "Costmap chưa hiển thị: Nav2 costmap chưa active hoặc chưa có "
            "/global_costmap/costmap, /local_costmap/costmap. Kiểm tra lifecycle "
            "controller_server/planner_server và TF odom → base_footprint."
        )

    def _sync_rviz_frame_mode(self) -> None:
        if self._launch_alive("localization"):
            mode = "map_static"
        elif self._launch_alive("slam"):
            mode = "map"
        else:
            mode = "odom"
        self.ros.set_rviz_frame_mode(mode)

    def send_goal(self) -> None:
        if not self._launch_alive("navigation"):
            QMessageBox.warning(self, "Chưa bật Nav2", "Hãy bật Nav2 trước khi gửi đích.")
            return
        # A one-shot goal replaces the multi-waypoint loop as the sole Nav2
        # task; stop loop bookkeeping before submitting the replacement.
        if getattr(self, "delivery_loop_active", False):
            self.stop_delivery_loop()
        self.set_mode("NAV")
        label = self.overview_destination_name.text().strip() or "Goal"
        accepted = self.ros.navigate_to(
            self.goal_x.value(), self.goal_y.value(), self.goal_theta.value(), label=label
        )
        if accepted:
            destination = (self.goal_x.value(), self.goal_y.value(), self.goal_theta.value())
            self.route_map_view.selected_goal = destination[:2]
            self.route_map_view.active_route = [destination]
            self.route_map_view.goal_history.append(destination)
            self.route_map_view.goal_history = self.route_map_view.goal_history[-20:]
            self.route_map_view.update()
            self.statusBar().showMessage("Đã gửi đích tới Nav2.", 5000)

    def _remember_start_pose(self, x: float, y: float, yaw: float, source: str) -> None:
        """ADR-042: nhớ chỗ người dùng đặt robot trên map đang dùng ⇒ lần bật AMCL sau dùng lại; AI đọc để nói vị trí ban đầu."""
        from . import start_pose_store
        map_path = getattr(self, "localization_map", None)
        if map_path:
            start_pose_store.save(map_path, x, y, yaw, source)

    def on_rviz_initial_pose(self, x: float, y: float, yaw: float) -> None:
        self._remember_start_pose(x, y, yaw, "2D Pose Estimate (RViz)")

    def send_initial_pose(self) -> None:
        self.ros.send_initial_pose(
            self.goal_x.value(), self.goal_y.value(), self.goal_theta.value()
        )
        self._remember_start_pose(self.goal_x.value(), self.goal_y.value(), self.goal_theta.value(), "Đặt vị trí đầu (AMCL)")
        self.statusBar().showMessage("Đã gửi vị trí đầu cho AMCL.", 5000)

    def open_nav2_rviz(self) -> None:
        self.statusBar().showMessage(
            "RViz mapping đang mở đã có Navigation 2 panel, Nav2 Goal, costmap và quỹ đạo.",
            6000,
        )

    def enable_gamepad(self) -> None:
        """Enable teleop only while MANUAL owns the base."""
        self._set_gamepad_enabled(self.mode == "MANUAL")

    # -- WSL2 <-> Windows gamepad bridge -------------------------------------- #
    def start_usb_gamepad(self) -> None:
        """Read a USB/Type-C controller directly through ``joy_node``.

        This is the wired path: the controller appears as ``/dev/input/js0``
        and no Windows/UDP bridge is involved.  On native Ubuntu it works as
        soon as the cable is plugged in.  Inside WSL2 the USB device must
        first be attached to the distro (``usbipd attach --wsl ...``).
        """
        if is_wsl() and not Path("/dev/input").exists():
            self._stop_launch("usb_joy")
            self._set_status_label(
                self.gamepad_status,
                "Tay cầm USB: Windows đã nhận, WSL chưa được cấp thiết bị",
                "#8b0000",
            )
            QMessageBox.information(
                self,
                "WSL2 chưa thấy tay cầm USB",
                "Tay cầm USB đang được Windows quản lý nên joy_node trong WSL2 "
                "không thể đọc trực tiếp.\n\n"
                "Nếu tay cầm vẫn cắm vào Windows, hãy dùng nút "
                "'Tay cầm Windows → WSL2 (Bluetooth/USB qua UDP)' ở ngay phía trên.\n\n"
                "Muốn dùng joy_node trực tiếp: chia sẻ thiết bị bằng usbipd rồi "
                "attach thiết bị vào WSL2; khi /dev/input xuất hiện mới bấm nút này. "
                "Lưu ý thao tác attach sẽ chuyển quyền sử dụng USB khỏi Windows.",
            )
            return

        # Only one /joy publisher may run at a time; stop the UDP bridge.
        self._stop_launch("wsl_joy_udp")
        # joy_laptop defaults to device_id 0; an empty `device_name:=` is
        # rejected by ros2 launch before the node can start.
        self._start_launch("usb_joy", "joy_laptop.launch.py")
        self._set_status_label(
            self.gamepad_status,
            "Tay cầm: USB/Type-C → joy_node (giữ L1 để chạy)",
            "#33691e",
        )
        if is_wsl():
            self.statusBar().showMessage(
                "Đã chạy joy_node USB/Type-C. Trong WSL2 hãy attach thiết bị trước: "
                "usbipd list  →  usbipd attach --wsl --busid <ID>.",
                12000,
            )
        else:
            self.statusBar().showMessage(
                "Đã chạy joy_node USB/Type-C (tự dùng /dev/input/js0).", 8000
            )

    def _start_wsl_udp_joy(self, *, restart: bool = False) -> None:
        """Start the WSL2 UDP bridge that republishes Windows input as ``/joy``."""
        if restart:
            self._stop_launch("wsl_joy_udp")
        if not self._launch_alive("wsl_joy_udp"):
            self._start_launch(
                "wsl_joy_udp", "joy_udp.launch.py",
                [f"windows_l1_bit:={self.windows_l1_bit.value()}"]
                if hasattr(self, "windows_l1_bit") else [],
            )

    def apply_windows_l1_mapping(self) -> None:
        """Restart only the UDP input bridge with the selected physical L1 bit."""
        if not self._launch_alive("wsl_joy_udp"):
            self.statusBar().showMessage(
                "Chọn nút Tay cầm Windows → WSL2 trước khi áp dụng ánh xạ L1.", 5000
            )
            return
        self._start_wsl_udp_joy(restart=True)
        self.statusBar().showMessage(
            f"Đã áp dụng WinMM bit {self.windows_l1_bit.value()} làm L1 deadman. "
            "Kiểm tra log: L1 nhận=có khi giữ L1.", 7000
        )

    def _launch_windows_sender(self):
        """Best-effort: run ``joy_win_sender.py`` on Windows through WSL interop."""
        if not is_wsl():
            return False, "không phải WSL2"
        script = find_sender_path()
        if script is None:
            return False, "không thấy tools/windows/joy_win_sender.py"
        exe = windows_python()
        if exe is None:
            return False, "không thấy python.exe/py.exe trên Windows"
        win_path = to_windows_path(script)
        if win_path is None:
            return False, "không dịch được đường dẫn sang Windows (wslpath)"
        command = sender_command(exe, win_path, sender_hosts(), DEFAULT_UDP_PORT)
        if self._launch_alive(self.windows_sender_role):
            return True, "sender đang chạy"
        try:
            self._start_process(self.windows_sender_role, command)
        except OSError as exc:
            return False, f"không chạy được chương trình Windows: {exc}"
        return True, win_path

    def start_windows_gamepad_udp(self) -> None:
        """Read the Windows controller from WSL2 through the UDP bridge."""
        # Stop the direct USB joy_node first: two /joy publishers would fight.
        self._stop_launch("usb_joy")
        if not is_wsl():
            QMessageBox.information(
                self, "Chỉ dành cho WSL2",
                "Nút này dùng khi Ubuntu chạy trong WSL2 (đường Windows → UDP → /joy).\n"
                "Trên Ubuntu thật, hãy ghép tay cầm rồi tự chạy joy_node "
                "(ros2 launch mecanum_robot joy_laptop.launch.py).",
            )
            return
        self._start_wsl_udp_joy(restart=True)
        ok, detail = self._launch_windows_sender()
        if ok:
            self._set_status_label(
                self.gamepad_status,
                "Tay cầm: đã mở cầu UDP — chờ Windows (giữ L1 để chạy)",
                "#33691e",
            )
            self.statusBar().showMessage(
                "Đã mở cầu UDP trong WSL2 và chạy chương trình gửi tay cầm trên Windows.", 9000
            )
        else:
            self._set_status_label(
                self.gamepad_status,
                "Tay cầm: cầu UDP đã mở — chưa chạy được phía Windows",
                "#e65100",
            )
            QMessageBox.information(
                self, "Đã mở cầu UDP",
                "Cầu UDP trong WSL2 đã mở, nhưng chưa tự chạy được chương trình Windows:\n"
                f"  {detail}\n\n"
                "Trên Windows hãy chạy (hoặc nháy đúp run_joy_sender.bat):\n"
                "  py joy_win_sender.py\n\n"
                "Node sẽ tự nhận và phát /joy ngay khi có dữ liệu.",
            )

    def stop_windows_gamepad_udp(self) -> None:
        """Stop the WSL2 UDP bridge (the Windows sender can be closed manually)."""
        self._stop_launch("wsl_joy_udp")

    def update_gamepad(self, data: dict) -> None:
        connected = bool(data.get("connected"))
        enabled = bool(data.get("enabled"))
        state = str(data.get("state", ""))
        # Turbo (R1) telemetry published by gamepad_driver: badge + the
        # turbo-adjusted speed ceilings so the driver sees the numbers live.
        turbo = bool(data.get("turbo", False))
        turbo_scale = float(data.get("turbo_scale", 1.6) or 1.6)
        scales = list(data.get("scales") or (0.22, 0.22, 0.90))
        turbo_text = ""
        if turbo:
            turbo_text = "  [R1 TURBO ×{:.1f} → vx≤{:.2f} vy≤{:.2f} wz≤{:.1f} m/s]".format(
                turbo_scale,
                float(scales[0]) * turbo_scale,
                float(scales[1]) * turbo_scale,
                float(scales[2]) * turbo_scale,
            )
        if not enabled:
            # The command topic may be discovered after the dashboard starts.
            # While MANUAL is selected, retry the enable interlock at low rate;
            # never re-enable teleop in AUTO, NAV, or STOP.
            if (
                self.mode == "MANUAL"
                and time.monotonic() - self.gamepad_command_last_sent >= 1.0
            ):
                self._set_gamepad_enabled(True)
            if connected:
                self._set_status_label(
                    self.gamepad_status,
                    f"Tay cầm: đã kết nối — đang khóa trong MODE {self.mode}; chọn ĐIỀU KHIỂN",
                    "#8a6d1d",
                )
            else:
                self._set_status_label(self.gamepad_status, "Tay cầm: chưa nhận dữ liệu /joy", "#5d1f1f")
        elif not connected:
            self._set_status_label(self.gamepad_status, "Tay cầm: mất kết nối /joy", "#8b0000")
        elif state == "active":
            # A joystick event is never allowed to claim the base implicitly.
            # The operator must select MANUAL; delayed samples during AUTO/NAV
            # are discarded at both this UI and the robot-controller gate.
            if self.mode != "MANUAL":
                if self.gamepad_enabled:
                    self._set_gamepad_enabled(False)
                self._set_status_label(
                    self.gamepad_status,
                    f"Tay cầm: khóa trong MODE {self.mode} — chọn ĐIỀU KHIỂN để dùng",
                    "#8b0000",
                )
                return
            twist = data.get("twist", [0.0, 0.0, 0.0])
            moving = any(abs(float(value)) > 1e-3 for value in twist)
            self._set_status_label(
                self.gamepad_status,
                (
                    "Tay cầm: đang phát lệnh  vx={:+.2f}  vy={:+.2f}  wz={:+.2f}{}".format(
                        *twist, turbo_text
                    ) if moving else "Tay cầm: deadman đã nhận, cần đang ở giữa — đẩy cần để chạy"
                ),
                "#e65100" if turbo else "#1b5e20",
            )
        else:
            pressed = data.get("pressed_buttons") or []
            deadman_button = int(data.get("deadman_button", 4))
            ready = (
                f"Tay cầm: có dữ liệu /joy; nút Linux đang nhấn={pressed}; "
                f"deadman={deadman_button} chưa được nhận. Với cầu UDP, "
                "xem WinMM buttons trong log và chỉnh Bit WinMM của L1"
                if connected and state == "deadman_released"
                else "Tay cầm: sẵn sàng (giữ L1)"
            )
            self._set_status_label(
                self.gamepad_status,
                ready + turbo_text,
                "#e65100" if turbo else "#33691e",
            )

    def update_navigation(self, data: dict) -> None:
        status = str(data.get("status", ""))
        # A goal can originate in RViz (/robot/rviz_goal_pose) or an external
        # Nav2 client. The controller only accepts motion in NAV mode, so a
        # goal accepted while the dashboard is in STOP must claim NAV here.
        if status in ("sending", "accepted", "route_sending", "route_accepted") and self.mode != "NAV":
            self.set_mode("NAV")
        if status in ("sending", "route_sending"):
            self._set_status_label(self.nav_status, "Nav2: đang gửi đích…", "#e65100")
        elif status in ("accepted", "route_accepted"):
            self._set_status_label(self.nav_status, "Nav2: đã nhận đích, đang di chuyển", "#e65100")
        elif status == "feedback":
            if self.motion_test_active and self.motion_test_current is not None:
                try:
                    self.motion_test_current["recoveries"] = max(
                        int(self.motion_test_current.get("recoveries", 0)),
                        int(data.get("recoveries", 0)),
                    )
                except (TypeError, ValueError):
                    pass
            self._set_status_label(
                self.nav_status,
                "Nav2: đang tới đích  x={:.2f} y={:.2f}".format(
                    float(data.get("x", 0.0)), float(data.get("y", 0.0))
                ),
                "#e65100",
            )
            if hasattr(self, "nav_progress_label"):
                from .nav_goal_math import progress_text
                self.nav_progress_label.setText(progress_text(data))
        elif status == "route_feedback":
            remaining = data.get("remaining")
            suffix = f", còn {remaining} goal" if remaining is not None else ""
            self._set_status_label(
                self.nav_status, f"Nav2: đang chạy tuyến{suffix}", "#e65100"
            )
        elif status == "finished":
            result = int(data.get("result", -1))
            self._set_status_label(
                self.nav_status,
                "Nav2: đã tới đích" if result == 4 else "Nav2: goal không thành công",
                "#1b5e20" if result == 4 else "#8b0000",
            )
            if self.motion_test_active:
                self._motion_on_nav_finished(result)
        elif status == "external_goal":
            # ADR-146: an RViz 2D Goal replaces the loop's goal; stop the loop
            # without cancelling the operator's new goal.
            if self.motion_test_active:
                self._motion_finish_test(
                    "Đã dừng vòng lặp: có goal khác (RViz) chen vào.", cancel_nav=False
                )
        elif status == "route_finished":
            if int(data.get("result", -1)) == 4:
                self._set_status_label(self.nav_status, "Nav2: đã hoàn thành tuyến", "#1b5e20")
            else:
                self._set_status_label(self.nav_status, "Nav2: tuyến không hoàn thành", "#8b0000")
        elif status in ("cancelled", "rejected"):
            if self.motion_test_active:
                self._motion_on_nav_error(str(data.get("detail", status)))
            self._set_status_label(self.nav_status, "Nav2: đã huỷ đích", "#5d1f1f")
        elif status == "error":
            if self.motion_test_active:
                self._motion_on_nav_error(str(data.get("detail", "error")))
            self._set_status_label(self.nav_status, f"Nav2 lỗi: {data.get('detail', '')}", "#8b0000")

    def open_rviz(self) -> None:
        if QProcess.execute("pgrep", ["-x", "rviz2"]) == 0:
            self.statusBar().showMessage("Hai cửa sổ RViz2 (Map + Robot 3D) đang chạy.", 5000)
            return
        self._start_launch("rviz", "rviz.launch.py")

    # ------------------------------------------------------------------
    # Optional 3D robot window
    # ------------------------------------------------------------------
    def _rviz_3d_pids(self) -> List[int]:
        """PIDs of the running 3D RViz window (matched on its config file)."""
        result = subprocess.run(
            ["pgrep", "-f", "mecanum_robot_3d.rviz"],
            capture_output=True, text=True, check=False,
        )
        pids: List[int] = []
        for line in result.stdout.split():
            try:
                pids.append(int(line))
            except ValueError:
                continue
        return pids

    def toggle_rviz_3d(self) -> None:
        """Open the 3D robot window, or close it when it is already open."""
        pids = self._rviz_3d_pids()
        if pids:
            self._stop_launch("rviz3d")
            for pid in pids:
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                    try:
                        os.kill(pid, sig)
                    except (ProcessLookupError, PermissionError):
                        break
                    time.sleep(0.4)
                    if not self._rviz_3d_pids():
                        break
            self._refresh_rviz_3d_button()
            self.statusBar().showMessage("Đã đóng cửa sổ RViz 3D.", 5000)
            return
        self._start_launch("rviz3d", "rviz_3d.launch.py")
        self._refresh_rviz_3d_button()
        self.statusBar().showMessage("Đang mở cửa sổ RViz 3D...", 5000)

    def _refresh_rviz_3d_button(self) -> None:
        """Keep the button text in sync with the real window state."""
        if not hasattr(self, "rviz_3d_button"):
            return
        running = bool(self._rviz_3d_pids())
        text = "Cửa sổ 3D: Đóng" if running else "Cửa sổ 3D: Mở"
        if self.rviz_3d_button.text() != text:
            self.rviz_3d_button.setText(text)

    def open_mapping(self) -> None:
        self.tabs.setCurrentWidget(self.nav_tab)
        self.start_slam()

    def _voxel_map_base(self, target: str) -> str:
        """ADR-079: file map gộp luôn là file MỚI, không đụng <target>.yaml/.pgm."""
        return target + "_voxel"

    def _save_slam_voxel_map(self, target: str, done) -> None:
        """Ghi /slam/voxel_projected_map ra <name>_voxel.yaml/.pgm rồi normalize như map gốc."""
        base = self._voxel_map_base(target)
        proc = QProcess(self)
        self._map_voxel_process = proc

        def voxel_saved(exit_code: int, _exit_status) -> None:
            if proc is self._map_voxel_process:
                self._map_voxel_process = None
            errors = bytes(proc.readAllStandardError()).decode(errors="replace").strip()
            output = bytes(proc.readAllStandardOutput()).decode(errors="replace").strip()
            if exit_code != 0 or not Path(base + ".yaml").is_file() or not Path(base + ".pgm").is_file():
                QMessageBox.warning(
                    self, "Chưa lưu được map gộp 3D",
                    "Map SLAM gốc vẫn an toàn và không bị ghi đè. Kiểm tra node "
                    "`slam_voxel_fusion` (/slam/voxel_projected_map) đã chạy chưa.\n\n"
                    + (errors or output or f"Mã thoát: {exit_code}"),
                )
            else:
                try:
                    normalized_voxel = normalize_saved_map(Path(base + ".yaml"))
                    self.refresh_saved_maps(normalized_voxel, reset_resume_selection=False, exact=True)
                    self.statusBar().showMessage(
                        f"Đã lưu map gộp 3D→2D: {normalized_voxel.name} (map gốc không đổi). "
                        "Kiểm tra bằng công cụ bản đồ của bạn trước khi dùng cho AMCL.", 10000,
                    )
                except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError, cv2.error) as exc:
                    self.refresh_saved_maps(Path(base + ".yaml"), reset_resume_selection=False, exact=True)
                    QMessageBox.warning(
                        self, "Map gộp đã lưu, chuẩn hóa chưa hoàn tất",
                        f"File {base}.yaml/.pgm vẫn có sẵn; map gốc không đổi.\n\nChi tiết: {exc}",
                    )
            done()

        proc.finished.connect(voxel_saved)
        proc.start("ros2", ["run", "nav2_map_server", "map_saver_cli", "-f", base,
                            "-t", "/slam/voxel_projected_map", "--free", str(SLAM_FREE_THRESH)])
        if proc.state() == QProcess.NotRunning:
            QMessageBox.warning(self, "Không chạy được", "Chưa cài nav2_map_server hoặc ROS chưa được source.")
            self._map_voxel_process = None
            done()

    def _finish_save_map_after_voxel(self, target: str, normalized_map) -> None:
        """Phần cũ của save_map: serialize pose graph / 3D, giữ nguyên khi không bake."""
        if not self._launch_alive("slam"):
            message = (
                f"Đã lưu map SLAM và chuẩn hóa biên: {normalized_map.name}"
                if normalized_map else f"Đã lưu map SLAM gốc: {target}.yaml"
            )
            self.statusBar().showMessage(message, 9000)
            return

        self._save_map_3d(target)
        # Serialize only after map_saver_cli has finished successfully.
        serialize_process = QProcess(self)
        self._map_serialize_process = serialize_process
        request = "{filename: " + target + "}"

        def serialized(serialize_exit_code: int, _serialize_exit_status) -> None:
            if serialize_process is self._map_serialize_process:
                self._map_serialize_process = None
            details = bytes(serialize_process.readAllStandardError()).decode(errors="replace").strip()
            if (
                serialize_exit_code == 0
                and Path(target + ".posegraph").is_file()
                and Path(target + ".data").is_file()
            ):
                message = (
                    f"Đã lưu map SLAM, map chuẩn hóa {normalized_map.name} và pose graph: {target}"
                    if normalized_map else f"Đã lưu map SLAM và pose graph gốc: {target}"
                )
            else:
                message = "Đã lưu map (chưa có pose graph)"
                QMessageBox.warning(
                    self,
                    "Đã lưu map, chưa lưu pose graph",
                    "Occupancy map YAML/PGM đã lưu. SLAM không trả về pose graph; "
                    "hãy kiểm tra dịch vụ /slam_toolbox/serialize_map. " + details,
                )
            self.finish_slam_after_save(message)

        serialize_process.finished.connect(serialized)
        serialize_process.start("ros2", [
            "service", "call", "/slam_toolbox/serialize_map",
            "slam_toolbox/srv/SerializePoseGraph", request,
        ])

    def save_map(self) -> None:
        status = self.latest_gateway_status
        current_odometry_unhealthy = (
            not status
            or status.get("encoder_odometry_stale")
            or not status.get("encoder_timing_valid", True)
        )
        if self._launch_alive("slam") and current_odometry_unhealthy:
            QMessageBox.warning(
                self,
                "Chưa xác nhận odometry ổn định",
                "Telemetry encoder hiện chưa ổn định. Hãy chờ ESP32 kết nối lại, "
                "odometry hợp lệ và robot đứng yên rồi thử lưu lại.",
            )
            return
        if self._launch_alive("slam") and self.slam_odometry_degraded:
            answer = QMessageBox.question(
                self,
                "Phiên SLAM từng mất encoder",
                "Phiên này từng mất telemetry encoder khi robot đang chạy nên một phần "
                "map có thể lệch. Hiện telemetry đã hồi phục. Bạn có thể lưu để kiểm tra "
                "map, nhưng không nên dùng map này cho điều hướng trước khi xem lại trong RViz.\n\n"
                "Lưu bản đồ dù có cảnh báo?",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer != QMessageBox.Yes:
                return
        map_dir = self._map_directory()
        target = str(map_dir / self._map_basename())
        if getattr(self, "_map_save_process", None) and self._map_save_process.state() != QProcess.NotRunning:
            self.statusBar().showMessage("Đang lưu bản đồ, vui lòng đợi hoàn tất.", 5000)
            return

        save_process = QProcess(self)
        self._map_save_process = save_process

        def map_saved(exit_code: int, _exit_status) -> None:
            if save_process is self._map_save_process:
                self._map_save_process = None
            output = bytes(save_process.readAllStandardOutput()).decode(errors="replace").strip()
            errors = bytes(save_process.readAllStandardError()).decode(errors="replace").strip()
            if exit_code != 0 or not Path(target + ".yaml").is_file() or not Path(target + ".pgm").is_file():
                QMessageBox.warning(
                    self,
                    "Lưu occupancy map thất bại",
                    "map_saver_cli không tạo đủ file YAML/PGM. Kiểm tra map đang được phát và ROS topic /map.\n\n"
                    + (errors or output or f"Mã thoát: {exit_code}"),
                )
                return

            normalized_map = None
            try:
                normalized_map = normalize_saved_map(Path(target + ".yaml"))
                self.refresh_saved_maps(normalized_map, reset_resume_selection=True, exact=True)
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError, cv2.error) as exc:
                self.refresh_saved_maps(Path(target + ".yaml"), reset_resume_selection=True, exact=True)
                QMessageBox.warning(
                    self,
                    "Map SLAM đã lưu, chuẩn hóa chưa hoàn tất",
                    "Map gốc vẫn an toàn và đã được đưa vào danh sách. Có thể thử "
                    f"chuẩn hóa lại sau.\n\nChi tiết: {exc}",
                )
            if self._slam_voxel_enabled():
                # ADR-079: map gốc đã lưu xong; chỉ sau đó mới ghi map gộp. Nếu node
                # fusion chưa có /map, map_saver_cli sẽ báo lỗi và map gốc vẫn an toàn.
                self._save_slam_voxel_map(
                    target, lambda: self._finish_save_map_after_voxel(target, normalized_map)
                )
                return
            self._finish_save_map_after_voxel(target, normalized_map)

        save_process.finished.connect(map_saved)
        # ADR-024: map_saver Humble mặc định free_thresh 0.25 nhưng ghi ô chưa biết = 205 (p = 0.196)
        # ⇒ map_server đọc lại thành TRỐNG (cả vùng ngoài tường thành đi được). 0.196 giữ 205 là chưa biết.
        save_process.start("ros2", ["run", "nav2_map_server", "map_saver_cli", "-f", target,
                                    "--free", str(SLAM_FREE_THRESH)])
        if save_process.state() == QProcess.NotRunning:
            QMessageBox.warning(self, "Không chạy được", "Chưa cài nav2_map_server hoặc ROS chưa được source.")
            self._map_save_process = None
            return
        self.statusBar().showMessage(f"Đang lưu occupancy map vào {target}…", 7000)

    def _set_sas_status(self, text: str) -> None:
        label = getattr(self, "sas_status", None)
        if label is not None:
            label.setText(text)

    def _selected_sas_map(self) -> Optional[Path]:
        combo = getattr(self, "sas_map_combo", None)
        data = combo.currentData() if combo is not None else None
        return Path(str(data)).resolve() if data else None

    def _on_sas_map_saved(self, map_yaml: str) -> None:
        """ADR-139 (thay ADR-098): "Lưu & gửi AMCL/Nav2" trong SAS ⇒ hỏi MỘT lần ⇒ STOP, chọn map mới, bật AMCL rồi Nav2.

        Map đã được lưu an toàn trước khi tới đây. "Chỉ lưu" ⇒ không đổi AMCL/Nav2 đang chạy. Robot vẫn đứng yên tới khi người dùng
        đặt 2D Pose Estimate + goal (Nav2 chỉ chạy khi có goal).
        """
        try:
            path = sas_map_editor.resolve_map_file(str(map_yaml), self._map_directory())
        except (OSError, TypeError, ValueError) as exc:
            self._set_sas_status(f"SAS: map vừa lưu không hợp lệ — {exc}")
            self.statusBar().showMessage(f"Map SAS không hợp lệ: {exc}", 10000)
            return

        active = self._launch_alive("localization") or self._launch_alive("navigation")
        self._set_sas_status(f"SAS: đã lưu map mới — {path.name}; đang chờ xác nhận")
        if not self._confirm_sas_run(path, active):
            if not active:
                # AMCL/Nav2 đang tắt: chọn sẵn map mới (+ forms/profile) để lần bật sau dùng đúng map.
                self._publish_saved_map(path)
                self.refresh_saved_maps(path, exact=True)
                self._set_sas_status(f"SAS: đã lưu & chọn map mới — {path.name}")
                self.statusBar().showMessage(
                    f"Đã lưu & chọn map mới cho AMCL/Nav2: {path.name}. Bấm Bật Nav2 khi sẵn sàng.", 12000)
                return
            self._refresh_sas_combo(path)
            self._set_sas_status(f"SAS: đã lưu map mới — {path.name}; giữ nguyên AMCL/Nav2 hiện tại")
            self.statusBar().showMessage(
                "Đã lưu map SAS. AMCL/Nav2 không đổi; chọn map này trong mục Bản đồ khi muốn dùng.", 12000,
            )
            return
        self._apply_sas_map_reload(path, start_nav=True)

    def _confirm_sas_run(self, path: Path, active: bool) -> bool:
        """Hỏi một lần: True = "Bật AMCL + Nav2" với map vừa lưu, False = "Chỉ lưu"."""
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Question)
        box.setWindowTitle("SAS Map Editor — map mới")
        box.setText("Map đã chỉnh sửa đã được lưu và xác thực.")
        box.setInformativeText(
            f"{path}\n\n"
            + ("AMCL/Nav2 đang dùng map cũ. " if active else "")
            + "Chọn “Bật AMCL + Nav2” sẽ đưa robot về STOP, dừng Nav2/AMCL cũ (nếu có), chọn map này rồi bật Nav2 (tự bật AMCL). "
            "Robot đứng yên tới khi bạn đặt 2D Pose Estimate và goal."
        )
        only_button = box.addButton("Chỉ lưu", QMessageBox.RejectRole)
        run_button = box.addButton("Bật AMCL + Nav2", QMessageBox.AcceptRole)
        box.setDefaultButton(run_button)
        box.exec_()
        return box.clickedButton() is run_button and box.clickedButton() is not only_button

    def _publish_saved_map(self, path: Path) -> bool:
        """Cập nhật forms/profile/meta runtime từ artifact của map vừa lưu."""
        out = path.parent
        forms = out / "virtual_layer_forms.yaml"
        profile = out / "nav2_cost_profiles.yaml"
        try:
            from . import nav2_virtual
            nav2_virtual.publish_forms(forms, path, profile)
        except (OSError, TypeError, ValueError) as exc:
            self._set_sas_status(f"SAS: map đã lưu nhưng chưa nạp runtime — {exc}")
            self.statusBar().showMessage(
                f"Map đã lưu nhưng chưa cập nhật forms/profile: {exc}", 12000,
            )
            return False
        return True

    def _refresh_sas_combo(self, path: Path) -> None:
        """Chỉ refresh ô SAS; không đổi lựa chọn AMCL/Nav2 đang dùng."""
        combo = getattr(self, "sas_map_combo", None)
        if combo is None:
            return
        try:
            entries = sas_map_editor.list_saved_maps(self._map_directory())
        except (OSError, TypeError, ValueError):
            return
        target = Path(path).resolve()
        combo.blockSignals(True)
        combo.clear()
        combo.addItem("-- Chọn map --", "")
        for entry in entries:
            p = Path(str(entry.get("path", ""))).resolve()
            combo.addItem(str(entry.get("name", p.stem)), str(p))
        idx = combo.findData(str(target))
        if idx >= 0:
            combo.setCurrentIndex(idx)
        combo.blockSignals(False)

    def _apply_sas_map_reload(self, path: Path, start_nav: bool = False) -> None:
        """Dừng Nav2/AMCL rồi nạp map mới. ``start_nav`` (ADR-139) ⇒ bật AMCL rồi Nav2 khi AMCL đã chạy với đúng map."""
        was_amcl = self._launch_alive("localization")
        was_nav = self._launch_alive("navigation")
        if start_nav:
            self.set_mode("STOP")
            if was_nav:
                self.stop_nav2()
            if was_amcl:
                self.stop_amcl()
            self._publish_saved_map(path)
            self.refresh_saved_maps(path, exact=True)
            self._set_sas_status(f"SAS: đang bật Nav2 (tự bật AMCL) với map {path.name}…")
            # ADR-140: AMCL cũ đã dừng ở trên (nạp lại đúng nội dung map mới) ⇒ start_nav2 tự bật AMCL rồi Nav2.
            self.start_nav2()
            return
        self.set_mode("STOP")
        if was_nav:
            self.stop_nav2()
        if was_amcl:
            self.stop_amcl()
        self._publish_saved_map(path)
        self.refresh_saved_maps(path, exact=True)
        self._set_sas_status(f"SAS: đã chọn map mới — {path.name}")
        if was_amcl:
            self.start_amcl()
            self.statusBar().showMessage(
                "Đã dừng Nav2/AMCL và bật lại AMCL với map mới. Kiểm tra localization rồi bật Nav2 thủ công.",
                15000,
            )
        else:
            self.statusBar().showMessage(
                "Đã chọn map mới cho Nav2; bấm Bật Nav2 khi sẵn sàng.",
                12000,
            )

    def open_sas_map_editor(self, _checked: bool = False, map_path: Optional[Path] = None) -> None:
        """ADR-093/094 — serve editor và mở thẳng map đã chọn trong ~/maps."""
        if map_path is None and isinstance(_checked, (str, Path)):
            map_path = Path(_checked)
        if map_path is None:
            # ADR-115: không mở SAS trắng/map cũ khi đã có map lưu gần nhất.
            map_path = self._selected_sas_map() or self._preferred_saved_map_path()
        if map_path is not None:
            try:
                map_path = sas_map_editor.resolve_map_file(str(map_path), self._map_directory())
            except (OSError, TypeError, ValueError) as exc:
                QMessageBox.warning(self, "SAS Map Editor", f"Map chọn không hợp lệ:\n{exc}")
                return
        try:
            if self._sas_editor_server is None:
                self._sas_editor_server = sas_map_editor.MapEditorServer(
                    root=sas_map_editor.web_root(),
                    on_map_saved=self.sas_map_saved.emit,
                )
            url = self._sas_editor_server.start()
            target = sas_map_editor.editor_url(url, map_path)
        except Exception as exc:
            QMessageBox.warning(self, "SAS Map Editor", f"Không mở được editor:\n{exc}")
            self._set_sas_status("SAS Map Editor: lỗi — xem hộp thoại")
            return

        if sas_map_editor.open_in_browser(target):
            suffix = f" · map={map_path.name}" if map_path is not None else ""
            self._set_sas_status(f"SAS Map Editor: đang chạy tại {url}{suffix}")
        else:
            QMessageBox.warning(
                self, "SAS Map Editor",
                f"Server đang chạy tại {target} nhưng không mở được trình duyệt. "
                "Hãy mở URL này thủ công.",
            )
            self._set_sas_status(f"SAS Map Editor: {target} (mở tay)")
        self.statusBar().showMessage(f"SAS Map Editor: {target}", 6000)

    def stop_background_threads(self) -> None:
        """Stop QThreads; also called from app.py when Ctrl+C bypasses closeEvent."""
        if hasattr(self, "fusion_worker") and self.fusion_worker.isRunning():
            self.fusion_worker.requestInterruption()
            self.fusion_worker.wait(2500)
        if self.camera_stream is not None:
            self.camera_stream.requestInterruption()
            self.camera_stream.wait(3500)
        probe = getattr(self, "_camera_health_probe", None)
        if probe is not None and probe.isRunning():
            probe.wait(1500)
        sas_server = getattr(self, "_sas_editor_server", None)
        if sas_server is not None:
            sas_server.stop()
            self._sas_editor_server = None
        self.set_ai_yolo_view_active(False)

    def closeEvent(self, event) -> None:
        self.stop_background_threads()
        self.ros.send_gamepad(False)
        self.ros.send_command("both", "STOP")
        self.ros.send_twist(0.0, 0.0, 0.0)
        self.stop_all_navigation()
        event.accept()

    # ========================================================================
    # Robot config paths (chỉ đọc; costmap nằm ở SAS Map Editor)
    # ========================================================================
    def _slam_nav2_config_path(self) -> Path:
        # dashboard.py lives in <package>/mecanum_robot/.  The package's
        # source config directory is therefore one parent up, not two.
        return Path(__file__).resolve().parents[1] / "config" / "robot.yaml"

    def load_nav_speed_config(self) -> None:
        """ADR-094 Phase 5: chỉ nạp tốc độ/PWM Nav2 còn dùng ở tab Bản đồ.

        Tab ``SLAM && Nav2`` đã bị bỏ để tránh xung đột costmap với SAS. Các
        thông số SLAM/smoother/behavior giữ nguyên trong file cấu hình; dashboard
        không còn đường ghi ``nav2_params.yaml`` từ UI.
        """
        path = self._slam_nav2_config_path()
        try:
            with open(path, "r", encoding="utf-8") as f:
                doc = yaml.safe_load(f) or {}
        except (OSError, yaml.YAMLError) as exc:
            self.statusBar().showMessage(f"Không đọc được {path.name}: {exc}", 5000)
            return
        controller = doc.get("robot_controller", {}).get("ros__parameters", {})
        speed_values = {
            "nav_max_xy_speed_mps": (self.nav_speed_xy, 0.25),
            "nav_max_lateral_speed_mps": (self.nav_speed_lateral, 0.18),
            "nav_max_rotation_radps": (self.nav_speed_rotation, 1.1),
        }
        for key, (field, default) in speed_values.items():
            try:
                field.setValue(float(controller.get(key, default)))
            except (TypeError, ValueError):
                field.setValue(default)
        try:
            # ADR-131: one visible PWM slider.  Keep the legacy scale fixed at
            # 100% so the PWM slider alone controls the Nav2 speed envelope.
            self.nav_speed_slider.setValue(100)
            self.nav_pwm_slider.setValue(
                max(NAV_PWM_OPERATIONAL_MIN, min(MANUAL_PWM_MAX, int(controller.get("nav_pwm_limit", 200))))
            )
        except (TypeError, ValueError):
            pass
