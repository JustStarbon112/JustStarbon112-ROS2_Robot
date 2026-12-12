"""Shared imports and helpers cho canvas bản đồ Nav2 trong dashboard chính.
"""
from __future__ import annotations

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
    QFileDialog,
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

from mecanum_robot.ros_bridge import DashboardRosNode
from mecanum_robot import ui_theme
from mecanum_robot.ui_theme import hint, set_role
from mecanum_robot.ui_widgets import CameraView, UiLagProbe
from mecanum_robot.map_cleanup import (OCCUPIED, SLAM_FREE_THRESH, CleanupParams, auto_clean, classes_from_gray,
                          clear_outside_walls, clean_working_map, describe_report, dominant_wall_angle,
                          gray_from_classes, nav2_ready_clean, remove_single_cell_noise, slam_unknown_misread,
                          snap_angle, uniform_walls, wall_segments, WorkingCleanParams, WorkingCleanResult,
                          working_clean_signature)
from mecanum_robot.http_mjpeg_camera import HttpMjpegCamera
from mecanum_robot.camera_lidar_autocal import optical_from_laser, preferred_calibration_path
from mecanum_robot.camera_lidar_fusion import (
    load_calibration,
    resolve_calibration_path,
    load_extrinsic,
    make_overlay,
    overlay_dots,
    pair_scan_to_frame,
    project_laser_points,
    scan_to_laser_points,
)
from mecanum_robot.costmap_palette import costmap_cost_rgb
from mecanum_robot.map_normalizer import (
    WorkingNormalizeParams, classify_reference_obstacles, find_source_slam_map,
    normalize_saved_map, normalize_working_map, preview_normalize_saved_map,
    source_classes_on_grid, working_map_signature, write_normalized_map_preview,
)
from mecanum_robot.map_cleanup_v2 import CleanV2Params, clean_nav2_map_v2, describe_clean_v2
from mecanum_robot.map_quality import describe_thickness, diff_rgb, measure_map
from mecanum_robot.map_coords import MapMeta, cell_to_world, world_to_cell
from mecanum_robot.costmap_preview import (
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
    render_source_preview,
    suggest_cost_scaling,
    validate_costmap_config,
    _fill_small_classes,
    traversable_area_report,
)
from mecanum_robot.dds_health import WORKSPACE as DDS_WORKSPACE, hardware_dds_report
from mecanum_robot.virtual_geometry import (
    VirtualGeometryError, VirtualGeometryStore, clip_virtual_shapes_to_observed,
)
from mecanum_robot.control_logic import (
    MANUAL_PWM_MIN,
    MANUAL_PWM_MAX,
    pwm_fraction,
    pwm_to_rpm,
    keyboard_motion_angle,
    parse_wheel_pid,
    serial_link_is_fresh,
    wheel_pid_command,
)
from mecanum_robot.encoder_store import (
    DEFAULT_ENCODER_CPR,
    delete_encoder_cpr,
    load_encoder_cpr,
    save_encoder_cpr,
    validate_encoder_cpr,
)
from mecanum_robot.kinematics import (
    angle_pwm_to_twist,
    body_to_wheel_rpm,
    mass_limited_twist,
    rpm_to_mps,
)
from mecanum_robot.motor_polarity_store import DEFAULT_MOTOR_POLARITY, load_motor_polarity
# Two gamepad paths are exposed in the UI: Windows -> UDP (Bluetooth or
# USB/Type-C plugged into Windows) and a direct USB/Type-C joy_node.
from mecanum_robot.wsl_gamepad import (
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




# === tool chỉnh bản đồ UI (official) ===

