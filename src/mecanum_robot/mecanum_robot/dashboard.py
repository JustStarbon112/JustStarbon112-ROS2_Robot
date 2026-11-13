import os
import json
import yaml
import cv2
import numpy as np
import math
import signal
import subprocess
import time
import shutil
import tempfile
import threading
from pathlib import Path
from typing import Dict, List, Optional

from PyQt5.QtCore import QEvent, Qt, QProcess, QTimer, QRectF, QPointF, QThread, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap, QPainter, QColor, QPen, QBrush, QPainterPath, QPolygonF, QFont
from PyQt5.QtWidgets import (
    QComboBox,
    QAbstractItemView,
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
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QStatusBar,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)
from ament_index_python.packages import get_package_share_directory

from .ros_bridge import DashboardRosNode
from .http_mjpeg_camera import HttpMjpegCamera
from .camera_lidar_fusion import (
    load_calibration,
    resolve_calibration_path,
    load_extrinsic,
    make_overlay,
    pair_scan_to_frame,
    project_laser_points,
    scan_to_laser_points,
)
from .costmap_palette import costmap_cost_rgb
from .map_normalizer import normalize_saved_map
from .ground_plot import GroundPlot
from .control_logic import (
    MANUAL_PWM_MIN,
    keyboard_motion_angle,
    parse_wheel_pid,
    serial_link_is_fresh,
    wheel_pid_command,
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
                width, height, K, D, reprojection_error = load_calibration(self.calibration_path)
                # Validate the measured base_link camera pose. camera_tf must
                # have been explicitly enabled in the launch/xacro TF tree.
                load_extrinsic(self.extrinsic_path)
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
                T = self.dashboard.ros.fusion_transform_matrix()
                projected = project_laser_points(points, T, K, D, width, height)
                rgb = frame.convertToFormat(QImage.Format_RGB888)
                raw = rgb.bits().asstring(rgb.byteCount())
                image = np.frombuffer(raw, dtype=np.uint8).reshape((height, rgb.bytesPerLine()))[:, :width * 3].reshape((height, width, 3))
                colors = self.settings.get("distance_color", {})
                overlay = make_overlay(image, projected,
                                       float(colors.get("minimum_m", 0.2)),
                                       float(colors.get("maximum_m", 4.0)))
                result = QImage(overlay.data, width, height, width * 3, QImage.Format_RGB888).copy()
            except Exception as exc:  # TF lookup may wait until the static frames enter its buffer.
                self._emit_status("WAITING_TF", detail=str(exc))
                self.msleep(200)
                continue
            now_mono = time.monotonic()
            fps = (0.0 if self._last_processed_monotonic is None else
                   1.0 / max(1e-6, now_mono - self._last_processed_monotonic))
            self._last_processed_monotonic = now_mono
            self.overlay_ready.emit(result, {
                "status": "FUSION_OK",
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
PWM_MANUAL_MAX = 255
NAV_PWM_OPERATIONAL_MIN = 120
PWM_MANUAL_DEFAULT = MANUAL_PWM_MIN
PWM_AUTO_DEFAULT = 130
PWM_REVERSE_DEFAULT = 115


def readonly_item(value="-") -> QTableWidgetItem:
    item = QTableWidgetItem(str(value))
    item.setTextAlignment(Qt.AlignCenter)
    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
    return item


class RouteMapView(QWidget):
    """Map-coordinate canvas with occupancy map and Nav2 GeoJSON graph overlay."""

    destination_selected = pyqtSignal(float, float)
    route_stroke_finished = pyqtSignal(object)
    route_node_selected = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 260)
        self.map_image = QImage()
        self.map_path = None
        self.origin = (0.0, 0.0, 0.0)
        self.resolution = 0.05
        self.nodes = []
        self.edges = []
        self.robot_pose = None
        self.global_costmap = None
        self.global_plan = []
        self.active_route = []
        self.goal_history = []
        self.named_destinations = []
        self.selected_goal = None
        self.interactive_goal = False
        self.edit_mode = False
        self.edit_tool = "brush"
        self.brush_size = 1
        self.paint_value = 0
        self._stroke_start = None
        self._stroke_last = None
        self._stroke_before = None
        self._mouse_down = False
        self._preview_end = None
        self._undo_stack = []
        self._redo_stack = []
        self.zoom = 1.0
        self.pan = QPointF(0, 0)
        self._polygon_points = []
        self._polygon_before = None
        self.selection_polygon = []
        self.route_draw_enabled = True
        self.node_select_enabled = False
        self.selected_node_id = None
        self._route_stroke = []
        self.setStyleSheet("background:#e8e4d8")

    def load_map(self, yaml_path: str) -> None:
        with open(yaml_path, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
        image_path = Path(config["image"])
        if not image_path.is_absolute():
            image_path = Path(yaml_path).parent / image_path
        image = QImage(str(image_path))
        if image.isNull():
            raise ValueError(f"Không đọc được ảnh map: {image_path}")
        origin = config.get("origin", [0.0, 0.0, 0.0])
        # RGB32 is required by QPainter for pixel editing. The saved PGM is
        # explicitly converted back to grayscale in save_map().
        self.map_image = image.convertToFormat(QImage.Format_RGB32)
        self.map_path = Path(yaml_path)
        self.map_config = config
        self.origin = (float(origin[0]), float(origin[1]), float(origin[2] if len(origin) > 2 else 0.0))
        self.resolution = float(config.get("resolution", 0.05))
        self.robot_pose = None
        self.global_costmap = None
        self.global_plan = []
        self.active_route = []
        self.goal_history = []
        self._undo_stack.clear()
        self._redo_stack.clear()
        self._polygon_points.clear()
        self._polygon_before = None
        self.selection_polygon.clear()
        self.update()

    def canvas_to_pixel(self, x: float, y: float):
        rect = self._map_rect()
        if rect is None:
            return None
        left, top, width, height = rect
        if not (left <= x <= left + width and top <= y <= top + height):
            return None
        return ((x - left) * self.map_image.width() / width,
                (y - top) * self.map_image.height() / height)

    def set_edit_mode(self, enabled: bool):
        self.edit_mode = bool(enabled)
        self.setCursor(Qt.CrossCursor if enabled else Qt.ArrowCursor)
        self.update()

    def _remember_image(self):
        self._undo_stack.append(self.map_image.copy())
        if len(self._undo_stack) > 30:
            self._undo_stack.pop(0)
        self._redo_stack.clear()

    def undo_edit(self):
        if self._undo_stack:
            self._redo_stack.append(self.map_image.copy())
            self.map_image = self._undo_stack.pop()
            self.update()

    def redo_edit(self):
        if self._redo_stack:
            self._undo_stack.append(self.map_image.copy())
            self.map_image = self._redo_stack.pop()
            self.update()

    def _draw_map_primitive(self, start, end, tool):
        if start is None or end is None:
            return
        painter = QPainter(self.map_image)
        color = QColor(self.paint_value, self.paint_value, self.paint_value)
        pen = QPen(color, max(1, int(self.brush_size)), Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(pen)
        painter.setBrush(Qt.NoBrush)
        if self.selection_polygon:
            painter.setClipPath(self._selection_path())
        if tool == "rectangle":
            painter.drawRect(QRectF(QPointF(*start), QPointF(*end)).normalized())
        elif tool == "ellipse":
            painter.drawEllipse(QRectF(QPointF(*start), QPointF(*end)).normalized())
        elif tool == "line":
            painter.drawLine(QPointF(*start), QPointF(*end))
        else:
            painter.drawLine(QPointF(*start), QPointF(*end))
        painter.end()
        self.update()

    def _selection_path(self):
        path = QPainterPath()
        if self.selection_polygon:
            path.moveTo(QPointF(*self.selection_polygon[0]))
            for point in self.selection_polygon[1:]:
                path.lineTo(QPointF(*point))
            path.closeSubpath()
        return path

    def _push_undo(self, image):
        self._undo_stack.append(image)
        if len(self._undo_stack) > 30:
            self._undo_stack.pop(0)
        self._redo_stack.clear()

    def fill_selection(self, value=None):
        if len(self.selection_polygon) < 3:
            return
        before = self.map_image.copy()
        painter = QPainter(self.map_image)
        shade = self.paint_value if value is None else int(value)
        painter.fillPath(self._selection_path(), QColor(shade, shade, shade))
        painter.end()
        self._push_undo(before)
        self.update()

    def clear_selection(self):
        self.selection_polygon.clear()
        self._polygon_points.clear()
        self._polygon_before = None
        self.update()

    def _append_polygon_point(self, pixel):
        if not self._polygon_points or math.dist(self._polygon_points[-1], pixel) > 1.0:
            self._polygon_points.append(pixel)

    def _finish_polygon(self):
        points = self._polygon_points[:]
        if len(points) < 3:
            self._polygon_points.clear()
            self._polygon_before = None
            self.update()
            return
        if self.edit_tool == "selection":
            self.selection_polygon = points
        elif self.edit_tool in ("outline", "filled_polygon"):
            before = self._polygon_before if self._polygon_before is not None else self.map_image.copy()
            painter = QPainter(self.map_image)
            if self.selection_polygon:
                painter.setClipPath(self._selection_path())
            painter.setPen(QPen(QColor(self.paint_value, self.paint_value, self.paint_value),
                                max(1, int(self.brush_size)), Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.setBrush(QColor(self.paint_value, self.paint_value, self.paint_value)
                             if self.edit_tool == "filled_polygon" else Qt.NoBrush)
            path = QPainterPath(QPointF(*points[0]))
            for point in points[1:]:
                path.lineTo(QPointF(*point))
            path.closeSubpath()
            painter.drawPath(path)
            painter.end()
            self._push_undo(before)
        self._polygon_points.clear()
        self._polygon_before = None
        self.update()

    def load_graph(self, path: str) -> None:
        with open(path, "r", encoding="utf-8") as stream:
            graph = json.load(stream)
        self.nodes, self.edges = [], []
        for feature in graph.get("features", []):
            geom = feature.get("geometry", {})
            props = feature.get("properties", {})
            coords = geom.get("coordinates", [])
            if geom.get("type") == "Point" and len(coords) >= 2:
                self.nodes.append((int(props.get("id", len(self.nodes))), float(coords[0]), float(coords[1])))
            elif geom.get("type") in ("LineString", "MultiLineString"):
                lines = [coords] if geom["type"] == "LineString" else coords
                self.edges.append((int(props.get("startid", -1)), int(props.get("endid", -1)), lines))
        self.update()

    def world_to_pixel(self, x: float, y: float):
        if self.map_image.isNull():
            return None
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(yaw), math.sin(yaw)
        mx, my = c * dx + s * dy, -s * dx + c * dy
        return mx / self.resolution, self.map_image.height() - my / self.resolution

    def pixel_to_world(self, px: float, py: float):
        ox, oy, yaw = self.origin
        mx, my = px * self.resolution, (self.map_image.height() - py) * self.resolution
        c, s = math.cos(yaw), math.sin(yaw)
        return ox + c * mx - s * my, oy + s * mx + c * my

    def _map_rect(self):
        if self.map_image.isNull():
            return None
        margin = 16
        scale = min((self.width() - 2 * margin) / self.map_image.width(),
                    (self.height() - 2 * margin) / self.map_image.height()) * self.zoom
        w, h = self.map_image.width() * scale, self.map_image.height() * scale
        return (self.width() - w) / 2 + self.pan.x(), (self.height() - h) / 2 + self.pan.y(), w, h

    def _canvas_point(self, x: float, y: float):
        p = self.world_to_pixel(x, y)
        rect = self._map_rect()
        if p is None or rect is None:
            return None
        left, top, width, height = rect
        return QPointF(left + p[0] * width / self.map_image.width(),
                       top + p[1] * height / self.map_image.height())

    def mousePressEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self._pan_anchor = (event.pos(), self.pan)
            return
        if event.button() == Qt.LeftButton and not self.map_image.isNull():
            pixel = self.canvas_to_pixel(event.x(), event.y())
            if pixel is not None:
                if self.edit_mode:
                    if self.edit_tool in ("selection", "outline", "filled_polygon"):
                        if self._polygon_before is None:
                            self._polygon_before = self.map_image.copy()
                        self._append_polygon_point(pixel)
                        self.update()
                        return
                    self._mouse_down = True
                    self._stroke_start = pixel
                    self._stroke_last = pixel
                    self._preview_end = pixel
                    self._stroke_before = self.map_image.copy()
                    if self.edit_tool in ("brush", "eraser"):
                        self._draw_map_primitive(pixel, pixel, "brush")
                elif self.interactive_goal:
                    px, py = pixel
                    wx, wy = self.pixel_to_world(px, py)
                    self.selected_goal = (wx, wy)
                    self.destination_selected.emit(wx, wy)
                    self.update()
                else:
                    px, py = pixel
                    world = self.pixel_to_world(px, py)
                    if self.node_select_enabled:
                        nearest = min(self.nodes, key=lambda n: math.hypot(n[1] - world[0], n[2] - world[1]), default=None)
                        if nearest and math.hypot(nearest[1] - world[0], nearest[2] - world[1]) < max(0.12, 12 * self.resolution):
                            self.selected_node_id = nearest[0]
                            self.route_node_selected.emit(nearest[0])
                            self.update()
                    elif self.route_draw_enabled:
                        self._mouse_down = True
                        self._route_stroke = [world]
                        self.update()
            return
        super().mousePressEvent(event)

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton and self.edit_mode and self.edit_tool in ("selection", "outline", "filled_polygon"):
            pixel = self.canvas_to_pixel(event.x(), event.y())
            if pixel is not None:
                self._append_polygon_point(pixel)
            self._finish_polygon()
            return
        super().mouseDoubleClickEvent(event)

    def mouseMoveEvent(self, event):
        if hasattr(self, "_pan_anchor") and self._pan_anchor:
            start, old_pan = self._pan_anchor
            self.pan = old_pan + QPointF(event.pos() - start)
            self.update()
            return
        if self._mouse_down:
            pixel = self.canvas_to_pixel(event.x(), event.y())
            if pixel is not None:
                if self.route_draw_enabled and not self.edit_mode and not self.node_select_enabled:
                    world = self.pixel_to_world(*pixel)
                    if not self._route_stroke or math.dist(world, self._route_stroke[-1]) >= 0.025:
                        self._route_stroke.append(world)
                    self.update()
                    return
                self._preview_end = pixel
                if self.edit_tool in ("brush", "eraser") and self._stroke_last:
                    self._draw_map_primitive(self._stroke_last, pixel, "brush")
                    self._stroke_last = pixel
                else:
                    self.update()
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton and hasattr(self, "_pan_anchor"):
            self._pan_anchor = None
            return
        if event.button() == Qt.LeftButton and self._mouse_down:
            if self.route_draw_enabled and not self.edit_mode and not self.node_select_enabled:
                if len(self._route_stroke) == 1:
                    self._route_stroke.append(self._route_stroke[0])
                self.route_stroke_finished.emit(list(self._route_stroke))
                self._route_stroke.clear()
                self._mouse_down = False
                self.update()
                return
            end = self.canvas_to_pixel(event.x(), event.y()) or self._preview_end
            before = self._stroke_before
            if self.edit_tool in ("line", "rectangle", "ellipse"):
                self.map_image = before.copy()
                self._draw_map_primitive(self._stroke_start, end, self.edit_tool)
            if before is not None and self.map_image != before:
                self._undo_stack.append(before)
                if len(self._undo_stack) > 30:
                    self._undo_stack.pop(0)
                self._redo_stack.clear()
            self._mouse_down = False
            self._stroke_start = self._stroke_last = self._stroke_before = self._preview_end = None
            self.update()
            return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        self.zoom = max(1.0, min(12.0, self.zoom * (1.15 if event.angleDelta().y() > 0 else 1 / 1.15)))
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#e8e4d8"))
        rect = self._map_rect()
        if rect is None:
            painter.setPen(QColor("#dddddd"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Chọn bản đồ occupancy để hiển thị")
            return
        target = QRectF(*rect)
        paper = target.adjusted(-7, -7, 7, 7)
        painter.fillRect(paper, QColor("#fffdf5"))
        painter.setPen(QPen(QColor("#aaa493"), 1))
        painter.drawRect(paper)
        painter.drawImage(target, self.map_image)
        painter.setRenderHint(QPainter.Antialiasing)
        self._paint_global_costmap(painter)
        if len(self.global_plan) > 1:
            painter.setPen(QPen(QColor("#00bcd4"), 2.5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            plan_points = [self._canvas_point(x, y) for x, y in self.global_plan]
            for a, b in zip(plan_points, plan_points[1:]):
                if a and b:
                    painter.drawLine(a, b)
        for index, destination in enumerate(self.goal_history, start=1):
            point = self._canvas_point(destination[0], destination[1])
            if point:
                painter.setPen(QPen(QColor("white"), 1))
                painter.setBrush(QBrush(QColor("#00695c")))
                painter.drawEllipse(point, 5, 5)
                painter.setPen(QColor("#004d40"))
                painter.drawText(point + QPointF(6, -5), str(index))
        if len(self.active_route) > 1:
            painter.setPen(QPen(QColor("#ff8f00"), 2, Qt.DashLine, Qt.RoundCap, Qt.RoundJoin))
            route_points = [self._canvas_point(x, y) for x, y, *_ in self.active_route]
            for a, b in zip(route_points, route_points[1:]):
                if a and b:
                    painter.drawLine(a, b)
        for index, destination in enumerate(self.active_route, start=1):
            point = self._canvas_point(destination[0], destination[1])
            if point:
                painter.setPen(QPen(QColor("white"), 1))
                painter.setBrush(QBrush(QColor("#ff6d00")))
                painter.drawEllipse(point, 6, 6)
                painter.setPen(QColor("white"))
                painter.drawText(point + QPointF(7, -6), str(index))
        if self.edit_mode and self.zoom >= 2.0:
            painter.setPen(QPen(QColor(70, 80, 90, 34), 1))
            step = max(8, int(10 * target.width() / self.map_image.width()))
            x = target.left()
            while x < target.right():
                painter.drawLine(QPointF(x, target.top()), QPointF(x, target.bottom()))
                x += step
            y = target.top()
            while y < target.bottom():
                painter.drawLine(QPointF(target.left(), y), QPointF(target.right(), y))
                y += step
        for polygon, color, dashed in ((self.selection_polygon, QColor("#1565c0"), True),
                                       (self._polygon_points, QColor("#d50000"), False)):
            if polygon:
                screen_points = [QPointF(rect[0] + px * rect[2] / self.map_image.width(),
                                         rect[1] + py * rect[3] / self.map_image.height())
                                 for px, py in polygon]
                path = QPainterPath(screen_points[0])
                for point in screen_points[1:]:
                    path.lineTo(point)
                if polygon is self.selection_polygon and len(polygon) > 2:
                    path.closeSubpath()
                painter.setPen(QPen(color, 2, Qt.DashLine if dashed else Qt.SolidLine))
                painter.setBrush(Qt.NoBrush)
                painter.drawPath(path)
        if self._mouse_down and self.edit_tool in ("line", "rectangle", "ellipse") and self._stroke_start and self._preview_end:
            a = self._canvas_point(*self._stroke_start)
            b = self._canvas_point(*self._preview_end)
            painter.setPen(QPen(QColor("#ff00ff"), 2, Qt.DashLine))
            if self.edit_tool == "line":
                painter.drawLine(a, b)
            elif self.edit_tool == "ellipse":
                painter.drawEllipse(QRectF(a, b).normalized())
            else:
                painter.drawRect(QRectF(a, b).normalized())
        painter.setPen(QPen(QColor("#00bcd4"), 2))
        for _start, _end, lines in self.edges:
            for line in lines:
                points = [self._canvas_point(float(x), float(y)) for x, y, *_ in line]
                for a, b in zip(points, points[1:]):
                    if a and b:
                        painter.drawLine(a, b)
        if self._route_stroke:
            painter.setPen(QPen(QColor("#ff5722"), 3, Qt.DashLine, Qt.RoundCap, Qt.RoundJoin))
            points = [self._canvas_point(x, y) for x, y in self._route_stroke]
            for a, b in zip(points, points[1:]):
                if a and b:
                    painter.drawLine(a, b)
        node_points = {}
        for node_id, x, y in self.nodes:
            point = self._canvas_point(x, y)
            if point:
                node_points[node_id] = point
                selected = node_id == self.selected_node_id
                painter.setPen(QPen(QColor("#ffffff" if selected else "#ffca28"), 2 if selected else 1))
                painter.setBrush(QBrush(QColor("#00a8ff" if selected else "#ff5722")))
                painter.drawEllipse(point, 5, 5)
                painter.setPen(QColor("white"))
                painter.drawText(point + QPointF(6, -5), str(node_id))
        for label, x, y in self.named_destinations:
            point = self._canvas_point(x, y)
            if point:
                key = label.strip().casefold()
                color = (
                    QColor("#d50000") if "red" in key else
                    QColor("#2e7d32") if "green" in key else
                    QColor("#6d4c41") if "trash" in key or "defect" in key else
                    QColor("#01579b")
                )
                painter.setPen(QPen(QColor("white"), 2))
                painter.setBrush(QBrush(color))
                painter.drawEllipse(point, 8, 8)
                text_rect = QRectF(
                    point.x() + 10, point.y() - 9,
                    max(62, len(label) * 7 + 10), 19,
                )
                painter.setPen(Qt.NoPen)
                painter.setBrush(QBrush(QColor(255, 255, 255, 225)))
                painter.drawRoundedRect(text_rect, 4, 4)
                painter.setPen(QColor("#000000"))
                label_font = QFont(painter.font())
                label_font.setBold(True)
                painter.setFont(label_font)
                painter.drawText(text_rect.adjusted(5, 0, -3, 0), Qt.AlignVCenter, label)
        if self.selected_goal:
            point = self._canvas_point(*self.selected_goal)
            if point:
                painter.setPen(QPen(QColor("#ff1744"), 2))
                painter.setBrush(QBrush(QColor("#ff1744")))
                painter.drawEllipse(point, 6, 6)
                painter.drawLine(point + QPointF(-10, 0), point + QPointF(10, 0))
                painter.drawLine(point + QPointF(0, -10), point + QPointF(0, 10))
        if self.robot_pose:
            x, y, theta = self.robot_pose
            point = self._canvas_point(x, y)
            if point:
                painter.setPen(QPen(QColor("#00e676"), 3))
                painter.setBrush(QBrush(QColor("#00e676")))
                painter.drawEllipse(point, 6, 6)
                nose = self._canvas_point(x + 0.25 * math.cos(theta), y + 0.25 * math.sin(theta))
                if nose:
                    painter.drawLine(point, nose)

    @staticmethod
    def _cost_color(value: int) -> QColor:
        # OccupancyGrid represents Nav2 costs as 0..100; use the same
        # full-range palette as the RViz PointCloud2 renderer.
        scaled = round(max(0, min(100, int(value))) * 255.0 / 100.0)
        return QColor(*costmap_cost_rgb(scaled), 185)

    def _paint_global_costmap(self, painter: QPainter) -> None:
        grid = self.global_costmap
        if not grid or grid.get("frame_id") != "map":
            return
        width, height = grid["width"], grid["height"]
        resolution = grid["resolution"]
        ox, oy, yaw = grid["origin"]
        c, s = math.cos(yaw), math.sin(yaw)
        for index, value in enumerate(grid["data"]):
            if value <= 0:
                continue
            gx, gy = index % width, index // width  # OccupancyGrid rows start at the bottom.
            x0, y0 = gx * resolution, gy * resolution
            corners = []
            for lx, ly in ((x0, y0), (x0 + resolution, y0),
                           (x0 + resolution, y0 + resolution), (x0, y0 + resolution)):
                wx, wy = ox + c * lx - s * ly, oy + s * lx + c * ly
                point = self._canvas_point(wx, wy)
                if point is not None:
                    corners.append(point)
            if len(corners) == 4:
                painter.setPen(Qt.NoPen)
                painter.setBrush(QBrush(self._cost_color(value)))
                painter.drawPolygon(QPolygonF(corners))


class RouteGraphDialog(QDialog):
    """Small Humble-compatible route graph editor for Nav2 GeoJSON graphs."""

    map_saved = pyqtSignal(str)
    graph_saved = pyqtSignal(str)
    map_selected = pyqtSignal(str)

    def __init__(self, map_yaml: str, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Nav2 Route Tool — Map & Route Designer")
        self.resize(1440, 900)
        self.map_yaml = Path(map_yaml).resolve()
        self.graph_path = None
        self.normalization_applied = False
        self.view = RouteMapView(self)
        self.view.setMinimumSize(600, 420)
        self.view.load_map(str(self.map_yaml))
        self.nodes = []
        self.edges = []
        self.graph_path = self.map_yaml.with_name(f"{self.map_yaml.stem}_route_graph.geojson")
        layout = QVBoxLayout(self)
        map_select_row = QHBoxLayout()
        map_select_row.addWidget(QLabel("Map đã lưu trong ~/maps"))
        self.saved_map_combo = QComboBox()
        self.refresh_map_button = QPushButton("↻ Nạp danh sách")
        map_select_row.addWidget(self.saved_map_combo, 1)
        map_select_row.addWidget(self.refresh_map_button)
        layout.addLayout(map_select_row)
        self.refresh_saved_map_list()
        self.saved_map_combo.currentIndexChanged.connect(self.select_saved_map)
        self.refresh_map_button.clicked.connect(self.refresh_saved_map_list)
        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("Chế độ"))
        self.interaction_combo = QComboBox()
        self.interaction_combo.addItems(["Chỉnh occupancy map", "Vẽ route graph"])
        self.interaction_combo.currentIndexChanged.connect(self._set_interaction_mode)
        toolbar.addWidget(self.interaction_combo)
        toolbar.addWidget(QLabel("Công cụ"))
        self.tool_combo = QComboBox()
        self.tool_combo.addItem("Bút vẽ", "brush")
        self.tool_combo.addItem("Bút tẩy", "eraser")
        self.tool_combo.addItem("Đường thẳng", "line")
        self.tool_combo.addItem("Hình chữ nhật", "rectangle")
        self.tool_combo.addItem("Hình elip", "ellipse")
        self.tool_combo.addItem("Phác viền đa giác", "outline")
        self.tool_combo.addItem("Tô đa giác", "filled_polygon")
        self.tool_combo.addItem("Chọn vùng theo viền", "selection")
        self.tool_combo.currentIndexChanged.connect(self._set_editor_tool)
        toolbar.addWidget(self.tool_combo)
        toolbar.addWidget(QLabel("Cỡ cọ"))
        self.brush_size_spin = QSpinBox()
        self.brush_size_spin.setRange(1, 40)
        self.brush_size_spin.setValue(2)
        self.brush_size_spin.setSuffix(" px")
        self.brush_size_spin.valueChanged.connect(
            lambda value: setattr(self.view, "brush_size", value)
        )
        toolbar.addWidget(self.brush_size_spin)
        toolbar.addWidget(QLabel("Giá trị PGM"))
        self.paint_value_spin = QSpinBox()
        self.paint_value_spin.setRange(0, 255)
        self.paint_value_spin.setValue(0)
        self.paint_value_spin.setToolTip("Giá trị pixel ảnh occupancy: đen/trắng tùy negate trong YAML.")
        self.paint_value_spin.valueChanged.connect(
            lambda value: setattr(self.view, "paint_value", value)
        )
        toolbar.addWidget(self.paint_value_spin)
        for label, value, color in (
            ("Tường", 0, "#202020"),
            ("Vùng trống", 254, "#e8e8e8"),
            ("Chưa biết", 205, "#999999"),
        ):
            button = QPushButton(label)
            button.setStyleSheet(f"background:{color}; color:{'#fff' if value == 0 else '#111'}")
            button.clicked.connect(lambda _checked=False, v=value: self.paint_value_spin.setValue(v))
            toolbar.addWidget(button)
        layout.addLayout(toolbar)
        edit_actions = QHBoxLayout()
        erase_selection = QPushButton("Tẩy vùng đã chọn")
        erase_selection.clicked.connect(lambda: self.view.fill_selection(254))
        fill_selection = QPushButton("Tô vùng đã chọn")
        fill_selection.clicked.connect(self.view.fill_selection)
        clear_selection = QPushButton("Bỏ chọn viền")
        clear_selection.clicked.connect(self.view.clear_selection)
        edit_actions.addWidget(erase_selection)
        edit_actions.addWidget(fill_selection)
        edit_actions.addWidget(clear_selection)
        edit_actions.addWidget(QLabel("Ngưỡng occupancy"))
        self.free_threshold = QDoubleSpinBox()
        self.free_threshold.setRange(0.01, 0.49)
        self.free_threshold.setSingleStep(0.01)
        self.free_threshold.setValue(float(self.view.map_config.get("free_thresh", 0.25)))
        self.free_threshold.setToolTip("Ô có xác suất vật cản thấp hơn ngưỡng này được chuẩn hóa thành vùng trống.")
        self.occupied_threshold = QDoubleSpinBox()
        self.occupied_threshold.setRange(0.51, 0.99)
        self.occupied_threshold.setSingleStep(0.01)
        self.occupied_threshold.setValue(float(self.view.map_config.get("occupied_thresh", 0.65)))
        self.occupied_threshold.setToolTip("Ô có xác suất vật cản cao hơn ngưỡng này được chuẩn hóa thành vật cản.")
        edit_actions.addWidget(self.free_threshold)
        edit_actions.addWidget(self.occupied_threshold)
        normalize = QPushButton("Chuẩn hóa occupancy")
        normalize.setToolTip("Phân loại ảnh theo free_thresh/occupied_thresh trong YAML, giữ vùng chưa biết và hỗ trợ Hoàn tác.")
        normalize.clicked.connect(self.normalize_occupancy_map)
        clean = QPushButton("Lọc nhiễu 1 ô")
        clean.setToolTip("Chỉ sửa điểm đơn lẻ và lỗ đơn ô được bao kín; xử lý bảo thủ, có thể Hoàn tác.")
        clean.clicked.connect(self.clean_single_cell_noise)
        edit_actions.addWidget(normalize)
        edit_actions.addWidget(clean)
        smooth_contours = QPushButton("Tạo map viền mịn cho Nav2")
        smooth_contours.setToolTip(
            "Tạo map YAML/PGM riêng, tăng độ phân giải và làm mịn đường biên vật cản. "
            "Map SLAM gốc được giữ nguyên; map mới sẽ được chọn cho AMCL/Nav2."
        )
        smooth_contours.clicked.connect(self.create_contour_map)
        edit_actions.addWidget(smooth_contours)
        edit_actions.addStretch()
        edit_actions.addWidget(QLabel("Viền/chọn vùng: nhấp các đỉnh, nhấp đúp để kết thúc."))
        layout.addLayout(edit_actions)
        canvas_row = QHBoxLayout()
        canvas_row.addWidget(self.view, 1)
        route_panel = QVBoxLayout()
        route_panel.addWidget(QLabel("NAV2 ROUTE DESIGNER"))
        self.draw_route_button = QPushButton("✏  Vẽ tuyến liên tục")
        self.draw_route_button.setCheckable(True)
        self.draw_route_button.setChecked(True)
        self.draw_route_button.clicked.connect(self._toggle_route_drawing)
        route_panel.addWidget(self.draw_route_button)
        route_panel.addWidget(QLabel("Kéo chuột trên bản đồ để phác tuyến. Mỗi nét được nối thành các điểm route theo tọa độ map."))
        self.route_spacing = QDoubleSpinBox()
        self.route_spacing.setRange(0.05, 2.0)
        self.route_spacing.setSingleStep(0.05)
        self.route_spacing.setValue(0.20)
        self.route_spacing.setSuffix(" m giữa điểm")
        route_panel.addWidget(self.route_spacing)
        self.select_node_button = QPushButton("Chọn điểm để xóa")
        self.select_node_button.setCheckable(True)
        self.select_node_button.toggled.connect(self._toggle_node_selection)
        route_panel.addWidget(self.select_node_button)
        self.node_list = QListWidget()
        self.node_list.currentRowChanged.connect(self._select_node_from_list)
        route_panel.addWidget(self.node_list, 1)
        delete_node = QPushButton("Xóa điểm đang chọn")
        delete_node.clicked.connect(self.delete_selected_node)
        route_panel.addWidget(delete_node)
        panel_clear = QPushButton("Xóa toàn bộ tuyến")
        panel_clear.clicked.connect(self.clear_graph)
        route_panel.addWidget(panel_clear)
        fit = QPushButton("Căn vừa bản đồ")
        fit.clicked.connect(self._fit_map)
        route_panel.addWidget(fit)
        zoom_row = QHBoxLayout()
        zoom_out = QPushButton("−")
        zoom_out.clicked.connect(lambda: self._zoom_map(-1))
        zoom_in = QPushButton("+")
        zoom_in.clicked.connect(lambda: self._zoom_map(1))
        zoom_row.addWidget(zoom_out)
        zoom_row.addWidget(zoom_in)
        route_panel.addLayout(zoom_row)
        route_panel.addStretch()
        route_panel_widget = QWidget()
        route_panel_widget.setLayout(route_panel)
        route_panel_widget.setMinimumWidth(230)
        route_panel_widget.setMaximumWidth(300)
        canvas_row.addWidget(route_panel_widget)
        layout.addLayout(canvas_row, 1)
        row = QHBoxLayout()
        help_text = QLabel(
            f"Map: {self.view.map_image.width()}×{self.view.map_image.height()} px · "
            f"{self.view.resolution:g} m/px · nền giấy phác thảo · cuộn zoom, giữ chuột giữa để pan."
        )
        row.addWidget(help_text, 1)
        self.tool_status = QLabel("Sẵn sàng chỉnh sửa. Bản gốc được sao lưu .bak khi lưu.")
        self.tool_status.setStyleSheet("color:#455a64; font-size:11px")
        row.addWidget(self.tool_status, 1)
        undo = QPushButton("Hoàn tác")
        undo.clicked.connect(self.view.undo_edit)
        redo = QPushButton("Làm lại")
        redo.clicked.connect(self.view.redo_edit)
        reload_map = QPushButton("Khôi phục bản đã lưu")
        reload_map.clicked.connect(self.reload_saved_map)
        save_map = QPushButton("Lưu occupancy map")
        save_map.setStyleSheet("font-weight:700; background:#2e7d32; color:white")
        save_map.clicked.connect(self.save_map)
        clear = QPushButton("Xóa route graph")
        clear.clicked.connect(self.clear_graph)
        load = QPushButton("Mở GeoJSON…")
        load.clicked.connect(self.open_graph)
        save = QPushButton("Lưu GeoJSON…")
        save.clicked.connect(self.save_graph)
        self.graph_action_buttons = (clear, load, save)
        self._set_interaction_mode(0)
        for button in (undo, redo, reload_map, save_map):
            row.addWidget(button)
        row.addStretch()
        row.addWidget(clear)
        row.addWidget(load)
        row.addWidget(save)
        layout.addLayout(row)
        self.view.route_stroke_finished.connect(self.add_route_stroke)
        self.view.route_node_selected.connect(self._select_node_id)
        if self.graph_path.is_file():
            try:
                self._load_graph_file(self.graph_path)
            except (OSError, ValueError, KeyError, TypeError):
                pass
        self._refresh_view()

    def refresh_saved_map_list(self) -> None:
        current = str(self.map_yaml.resolve())
        maps = sorted(Path.home().joinpath("maps").glob("*.yaml"), key=lambda item: item.name.lower())
        self.saved_map_combo.blockSignals(True)
        self.saved_map_combo.clear()
        for path in maps:
            self.saved_map_combo.addItem(path.stem, str(path.resolve()))
        index = self.saved_map_combo.findData(current)
        if index >= 0:
            self.saved_map_combo.setCurrentIndex(index)
        self.saved_map_combo.blockSignals(False)

    def select_saved_map(self, index: int) -> None:
        selected = self.saved_map_combo.itemData(index)
        if not selected or Path(selected).resolve() == self.map_yaml:
            return
        answer = QMessageBox.question(
            self, "Mở map khác",
            "Chuyển map sẽ bỏ các chỉnh sửa occupancy và route graph chưa lưu. Tiếp tục?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            self.refresh_saved_map_list()
            return
        try:
            self.map_yaml = Path(selected).resolve()
            self.normalization_applied = False
            self.view.load_map(str(self.map_yaml))
            self.free_threshold.setValue(float(self.view.map_config.get("free_thresh", 0.25)))
            self.occupied_threshold.setValue(float(self.view.map_config.get("occupied_thresh", 0.65)))
            self.graph_path = self.map_yaml.with_name(f"{self.map_yaml.stem}_route_graph.geojson")
            self.nodes, self.edges = [], []
            if self.graph_path.is_file():
                self._load_graph_file(self.graph_path)
            else:
                self._refresh_view()
            self.map_selected.emit(str(self.map_yaml))
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
            QMessageBox.warning(self, "Không mở được map", str(exc))
            self.refresh_saved_map_list()

    def _occupancy_class(self, pixel: int) -> int:
        free = self.free_threshold.value()
        occupied = self.occupied_threshold.value()
        negate = int(self.view.map_config.get("negate", 0)) != 0
        probability = pixel / 255.0 if negate else (255 - pixel) / 255.0
        if probability >= occupied:
            return 2
        if probability <= free:
            return 0
        return 1

    def _canonical_pixel(self, classification: int) -> int:
        free = self.free_threshold.value()
        occupied = self.occupied_threshold.value()
        negate = int(self.view.map_config.get("negate", 0)) != 0
        unknown = round(((free + occupied) * 0.5 if negate
                         else 1.0 - (free + occupied) * 0.5) * 255)
        return (0, unknown, 255)[classification] if negate else (255, unknown, 0)[classification]

    def normalize_occupancy_map(self) -> None:
        """Snap grayscale map pixels to occupied/free/unknown using YAML thresholds."""
        if self.free_threshold.value() >= self.occupied_threshold.value():
            QMessageBox.warning(self, "Ngưỡng không hợp lệ", "Ngưỡng vùng trống phải nhỏ hơn ngưỡng vật cản.")
            return
        image = self.view.map_image.convertToFormat(QImage.Format_Grayscale8)
        width, height = image.width(), image.height()
        self.view._remember_image()
        counts = [0, 0, 0]
        for y in range(height):
            for x in range(width):
                classification = self._occupancy_class(image.pixelColor(x, y).red())
                counts[classification] += 1
                value = self._canonical_pixel(classification)
                self.view.map_image.setPixelColor(x, y, QColor(value, value, value))
        self.view.map_config["free_thresh"] = self.free_threshold.value()
        self.view.map_config["occupied_thresh"] = self.occupied_threshold.value()
        self.view.map_config["mode"] = "trinary"
        self.normalization_applied = True
        self.view.update()
        self.tool_status.setText(
            f"Chuẩn hóa: vật cản {counts[2]:,} ô · chưa biết {counts[1]:,} · trống {counts[0]:,}. Có thể Hoàn tác."
        )

    def clean_single_cell_noise(self) -> None:
        """Conservatively remove isolated occupied pixels and fill 1-cell holes."""
        if self.free_threshold.value() >= self.occupied_threshold.value():
            QMessageBox.warning(self, "Ngưỡng không hợp lệ", "Ngưỡng vùng trống phải nhỏ hơn ngưỡng vật cản.")
            return
        if not self.normalization_applied:
            self.normalize_occupancy_map()
            if not self.normalization_applied:
                return
        source = self.view.map_image.convertToFormat(QImage.Format_Grayscale8)
        width, height = source.width(), source.height()
        classes = [[self._occupancy_class(source.pixelColor(x, y).red())
                    for x in range(width)] for y in range(height)]
        edits = []
        for y in range(1, height - 1):
            for x in range(1, width - 1):
                state = classes[y][x]
                neighbors = [classes[yy][xx]
                             for yy in range(y - 1, y + 2)
                             for xx in range(x - 1, x + 2)
                             if (xx, yy) != (x, y)]
                if state == 2 and neighbors.count(2) == 0 and neighbors.count(0) == 8:
                    edits.append((x, y, 0))
                elif state == 0 and neighbors.count(2) == 8:
                    edits.append((x, y, 2))
        if not edits:
            self.tool_status.setText("Không tìm thấy nhiễu/lỗ đơn ô đủ điều kiện để sửa.")
            return
        self.view._remember_image()
        for x, y, state in edits:
            value = self._canonical_pixel(state)
            self.view.map_image.setPixelColor(x, y, QColor(value, value, value))
        self.view.map_config["mode"] = "trinary"
        self.normalization_applied = True
        self.view.update()
        self.tool_status.setText(f"Đã xử lý {len(edits)} ô nhiễu/lỗ đơn ô. Có thể Hoàn tác.")

    def create_contour_map(self) -> None:
        """Create/select the smoothed occupancy-grid map used by the robot."""
        if self.view._undo_stack:
            QMessageBox.warning(
                self,
                "Còn chỉnh sửa chưa lưu",
                "Hãy bấm 'Lưu occupancy map' trước, rồi tạo map viền mịn để các nét sửa "
                "được đưa vào bản đồ chuẩn hóa.",
            )
            return
        try:
            output = normalize_saved_map(self.map_yaml)
            self.map_yaml = output.resolve()
            self.graph_path = self.map_yaml.with_name(f"{self.map_yaml.stem}_route_graph.geojson")
            self.view.load_map(str(self.map_yaml))
            self.nodes, self.edges = [], []
            if self.graph_path.is_file():
                self._load_graph_file(self.graph_path)
            else:
                self._refresh_view()
            self.map_selected.emit(str(self.map_yaml))
            self.map_saved.emit(str(self.map_yaml))
            self.tool_status.setText(
                f"Đã tạo map viền mịn {self.map_yaml.name}; map SLAM gốc vẫn được giữ nguyên."
            )
            QMessageBox.information(
                self, "Đã chuẩn hóa bản đồ",
                f"Đã tạo {self.map_yaml.name} với độ phân giải mịn hơn.\n"
                "Dashboard đã chọn map này cho AMCL/Nav2 và sẽ đồng bộ RViz khi nạp lại localization.",
            )
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError, cv2.error) as exc:
            QMessageBox.warning(self, "Không chuẩn hóa được map", str(exc))

    def _toggle_route_drawing(self, checked):
        if checked and self.interaction_combo.currentIndex() != 1:
            self.interaction_combo.setCurrentIndex(1)
        self.view.route_draw_enabled = bool(checked)
        self.view.node_select_enabled = False
        self.select_node_button.blockSignals(True)
        self.select_node_button.setChecked(False)
        self.select_node_button.blockSignals(False)
        self.draw_route_button.setText("✏  Vẽ tuyến liên tục" if checked else "Bật vẽ tuyến")

    def _toggle_node_selection(self, checked):
        if checked and self.interaction_combo.currentIndex() != 1:
            self.interaction_combo.setCurrentIndex(1)
        self.view.node_select_enabled = bool(checked)
        self.view.route_draw_enabled = not bool(checked)
        self.draw_route_button.blockSignals(True)
        self.draw_route_button.setChecked(not checked)
        self.draw_route_button.blockSignals(False)
        self.draw_route_button.setText("✏  Vẽ tuyến liên tục" if not checked else "Bật vẽ tuyến")

    def _fit_map(self):
        self.view.zoom = 1.0
        self.view.pan = QPointF(0, 0)
        self.view.update()

    def _zoom_map(self, direction):
        self.view.zoom = max(1.0, min(12.0, self.view.zoom * (1.2 if direction > 0 else 1 / 1.2)))
        self.view.update()

    def _select_node_from_list(self, row):
        if 0 <= row < len(self.nodes):
            self.view.selected_node_id = self.nodes[row][0]
            self.view.update()

    def _select_node_id(self, node_id):
        self.view.selected_node_id = node_id
        row = next((i for i, node in enumerate(self.nodes) if node[0] == node_id), -1)
        self.node_list.setCurrentRow(row)
        self.view.update()

    def delete_selected_node(self):
        node_id = self.view.selected_node_id
        if node_id is None:
            return
        removed_index = next((i for i, node in enumerate(self.nodes) if node[0] == node_id), None)
        if removed_index is None:
            return
        self.nodes.pop(removed_index)
        self.edges = [(a - (a > removed_index), b - (b > removed_index))
                      for a, b in self.edges if a != removed_index and b != removed_index]
        self.nodes = [(i, x, y) for i, (_old, x, y) in enumerate(self.nodes)]
        self.view.selected_node_id = None
        self._refresh_view()

    def add_route_stroke(self, points):
        if not points:
            return
        spacing = self.route_spacing.value()
        sampled = [points[0]]
        carry = 0.0
        for a, b in zip(points, points[1:]):
            distance = math.dist(a, b)
            if distance <= 1e-6:
                continue
            steps = max(1, int((carry + distance) / spacing))
            first = spacing - carry if carry > 1e-6 else spacing
            d = first
            while d <= distance:
                t = d / distance
                sampled.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
                d += spacing
            carry = (carry + distance) % spacing
        if math.dist(sampled[-1], points[-1]) > spacing * 0.35:
            sampled.append(points[-1])
        previous = self.nodes[-1][0] if self.nodes else None
        for x, y in sampled:
            node_id = len(self.nodes)
            self.nodes.append((node_id, x, y))
            if previous is not None:
                self.edges.append((previous, node_id))
            previous = node_id
        self._refresh_view()

    def _refresh_node_list(self):
        self.node_list.blockSignals(True)
        self.node_list.clear()
        for node_id, x, y in self.nodes:
            self.node_list.addItem(f"{node_id:03d}   X {x:.2f}   Y {y:.2f} m")
        self.node_list.blockSignals(False)

    def _set_interaction_mode(self, index: int) -> None:
        map_editing = index == 0
        self.view.set_edit_mode(map_editing)
        if hasattr(self, "graph_action_buttons"):
            for button in self.graph_action_buttons:
                button.setEnabled(not map_editing)
        self.tool_combo.setEnabled(map_editing)
        self.brush_size_spin.setEnabled(map_editing)

    def _set_editor_tool(self, index: int) -> None:
        tool = self.tool_combo.itemData(index)
        self.view._polygon_points.clear()
        self.view._polygon_before = None
        self.view.edit_tool = tool
        if tool == "eraser":
            self.paint_value_spin.setValue(254)
        self.view.update()

    def reload_saved_map(self):
        answer = QMessageBox.question(
            self,
            "Khôi phục map",
            "Bỏ các nét chưa lưu và nạp lại ảnh occupancy hiện tại từ đĩa?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer == QMessageBox.Yes:
            self.view.load_map(str(self.map_yaml))
            self.normalization_applied = False
            self.free_threshold.setValue(float(self.view.map_config.get("free_thresh", 0.25)))
            self.occupied_threshold.setValue(float(self.view.map_config.get("occupied_thresh", 0.65)))

    def save_map(self):
        """Atomically replace the YAML-referenced PGM, keeping a .bak copy."""
        try:
            with self.map_yaml.open("r", encoding="utf-8") as stream:
                config = yaml.safe_load(stream) or {}
            image_path = Path(config["image"])
            if not image_path.is_absolute():
                image_path = self.map_yaml.parent / image_path
            image_path = image_path.resolve()
            if not image_path.is_file():
                raise FileNotFoundError(image_path)
            fd, temp_name = tempfile.mkstemp(prefix=f".{image_path.stem}_", suffix=".pgm", dir=str(image_path.parent))
            os.close(fd)
            try:
                grayscale = self.view.map_image.convertToFormat(QImage.Format_Grayscale8)
                if not grayscale.save(temp_name, "PGM"):
                    raise OSError("Qt không ghi được ảnh PGM")
                shutil.copy2(image_path, Path(f"{image_path}.bak"))
                os.replace(temp_name, image_path)
            finally:
                if os.path.exists(temp_name):
                    os.unlink(temp_name)
            if self.normalization_applied:
                self.view.map_config["mode"] = "trinary"
                self.view.map_config["free_thresh"] = self.free_threshold.value()
                self.view.map_config["occupied_thresh"] = self.occupied_threshold.value()
                yaml_backup = Path(f"{self.map_yaml}.bak")
                shutil.copy2(self.map_yaml, yaml_backup)
                fd, yaml_temp = tempfile.mkstemp(
                    prefix=f".{self.map_yaml.stem}_", suffix=".yaml", dir=str(self.map_yaml.parent)
                )
                os.close(fd)
                try:
                    Path(yaml_temp).write_text(
                        yaml.safe_dump(self.view.map_config, sort_keys=False, allow_unicode=True),
                        encoding="utf-8",
                    )
                    os.replace(yaml_temp, self.map_yaml)
                finally:
                    if os.path.exists(yaml_temp):
                        os.unlink(yaml_temp)
            self.view.map_image = QImage(str(image_path)).convertToFormat(QImage.Format_RGB32)
            self.view._undo_stack.clear()
            self.view._redo_stack.clear()
            self.normalization_applied = False
            self.view.update()
            self.map_saved.emit(str(self.map_yaml))
            QMessageBox.information(
                self,
                "Đã lưu occupancy map",
                f"Đã cập nhật {image_path.name}. Bản trước được sao lưu thành {image_path.name}.bak.\n\n"
                "Nếu AMCL/Nav2 đang chạy, hãy khởi động lại map_server/localization để nạp ảnh mới.",
            )
        except (OSError, KeyError, TypeError, yaml.YAMLError) as exc:
            QMessageBox.warning(self, "Không lưu được map", str(exc))

    def add_route_node(self, x: float, y: float):
        node_id = len(self.nodes)
        self.nodes.append((node_id, x, y))
        if node_id:
            prev = self.nodes[-2]
            self.edges.append((prev[0], node_id))
        self._refresh_view()

    def _refresh_view(self):
        self.view.nodes = list(self.nodes)
        self.view.edges = [(a, b, [[(self.nodes[a][1], self.nodes[a][2]),
                                    (self.nodes[b][1], self.nodes[b][2])]])
                           for a, b in self.edges]
        self.view.update()
        if hasattr(self, "node_list"):
            self._refresh_node_list()

    def clear_graph(self):
        self.nodes.clear()
        self.edges.clear()
        self._refresh_view()

    def open_graph(self):
        path, _ = QFileDialog.getOpenFileName(self, "Mở route graph", str(Path.home() / "maps"), "GeoJSON (*.geojson *.json)")
        if not path:
            return
        try:
            self._load_graph_file(Path(path))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            QMessageBox.warning(self, "GeoJSON không hợp lệ", str(exc))

    def _load_graph_file(self, path):
        with open(path, "r", encoding="utf-8") as stream:
            graph = json.load(stream)
            nodes = []
            for feature in graph.get("features", []):
                geom, props = feature.get("geometry", {}), feature.get("properties", {})
                if geom.get("type") == "Point":
                    coords = geom.get("coordinates", [])
                    if len(coords) >= 2:
                        nodes.append((int(props.get("id", len(nodes))), float(coords[0]), float(coords[1])))
            self.nodes = sorted(nodes)
            id_to_pos = {node[0]: index for index, node in enumerate(self.nodes)}
            source_edges = []
            for feature in graph.get("features", []):
                props = feature.get("properties", {})
                if "startid" in props and "endid" in props:
                    a, b = int(props["startid"]), int(props["endid"])
                    if a in id_to_pos and b in id_to_pos:
                        source_edges.append((id_to_pos[a], id_to_pos[b]))
            # Normalize ids to contiguous zero-based IDs for the editor.
            self.nodes = [(i, x, y) for i, (_old, x, y) in enumerate(self.nodes)]
            self.edges = source_edges
            self._refresh_view()
            self.graph_path = Path(path)
            self._refresh_view()

    def save_graph(self):
        path = self.graph_path
        if path is None:
            value, _ = QFileDialog.getSaveFileName(self, "Lưu route graph", str(self.map_yaml.with_name(f"{self.map_yaml.stem}_route_graph.geojson")), "GeoJSON (*.geojson)")
            if not value:
                return
            path = Path(value)
        features = []
        for node_id, x, y in self.nodes:
            features.append({"type": "Feature", "properties": {"id": node_id, "frame": "map"},
                             "geometry": {"type": "Point", "coordinates": [x, y]}})
        for edge_id, (a, b) in enumerate(self.edges):
            features.append({"type": "Feature", "properties": {"id": edge_id, "startid": a, "endid": b},
                             "geometry": {"type": "MultiLineString", "coordinates": [[[self.nodes[a][1], self.nodes[a][2]], [self.nodes[b][1], self.nodes[b][2]]]]}})
        try:
            path.write_text(json.dumps({"type": "FeatureCollection", "name": "graph", "features": features}, indent=2), encoding="utf-8")
            self.graph_path = path
            self.graph_saved.emit(str(path))
            QMessageBox.information(self, "Đã lưu", f"Đã lưu route graph: {path}")
        except OSError as exc:
            QMessageBox.warning(self, "Không lưu được", str(exc))


class Dashboard(QMainWindow):
    def __init__(self, ros_node: DashboardRosNode):
        super().__init__()
        self.ros = ros_node
        self.latest_gateway_status: Dict = {}
        self.map_pose_received = False
        self.map_pose_last_received = 0.0
        self.latest_map_pose = None
        self.nav2_pose_wait_deadline = None
        self.nav2_action_ready = False
        self.delivery_loop_active = False
        self.delivery_loop_round = 0
        self.delivery_loop_total = 0
        self.delivery_loop_retry_count = 0
        self.delivery_loop_waypoint_index = 0
        self.delivery_loop_batch_start_index = 0
        self.delivery_loop_batch_size = 0
        self.delivery_loop_points = []
        self.setWindowTitle("Mecanum Robot — Realtime Control & Mapping")
        self.resize(1920, 1080)
        self.move(0, 0)
        self.setMinimumSize(900, 700)
        self.mode = "STOP"
        self.camera_stream = None
        self._fusion_overlay_image = None
        self._fusion_frame_count = 0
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
        root_layout.addWidget(self.build_header())
        self.tabs = QTabWidget()
        self.tabs.addTab(self.build_overview(), "Điều khiển & Camera")
        self.tabs.addTab(self.build_drivetrain(), "Encoder & Động cơ")
        self.nav_tab = self.build_navigation()
        self.tabs.addTab(self.nav_tab, "Bản đồ & Điều hướng")
        self.tabs.addTab(self.build_configuration(), "Thông số xe")
        self.tabs.addTab(self.build_tuning(), "PID, PWM & Cảm biến")
        self.tabs.addTab(self.build_slam_nav2(), "SLAM & Nav2")
        self.tabs.addTab(self.build_labview_tcp(), "LabVIEW TCP")
        self.update_manual_pwm_label(self.pwm_slider.value())
        self.update_inverse_kinematics_preview()
        root_layout.addWidget(self.tabs, 1)
        self.setCentralWidget(root)
        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage("Đang chờ ROS telemetry…")
        self.ros.signals.esp32.connect(self.update_esp32)
        self.ros.signals.stm32.connect(self.update_stm32)
        self.ros.signals.gateway.connect(self.update_gateway)
        self.ros.signals.pose.connect(self.update_pose)
        self.ros.signals.imu.connect(self.update_imu)
        self.ros.signals.gamepad.connect(self.update_gamepad)
        self.ros.signals.navigation.connect(self.update_navigation)
        self.ros.signals.nav_goal_active.connect(self.update_nav_goal_active)
        self.ros.signals.nav2_ready.connect(self.update_nav2_ready)
        self.ros.signals.labview_tcp.connect(self.update_labview_tcp_status)
        self.ros.signals.global_costmap.connect(self.update_global_costmap)
        self.ros.signals.global_plan.connect(self.update_global_plan)
        self.ros.signals.rviz_costmap_visibility.connect(self.on_rviz_costmap_visibility_status)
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
        self.load_slam_nav2_config()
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

    def build_labview_tcp(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        box = QGroupBox("Kết nối TCP tới máy LabVIEW")
        form = QGridLayout(box)
        self.labview_ip = QLineEdit()
        self.labview_ip.setText("192.168.100.102")
        self.labview_tcp_port = QSpinBox()
        self.labview_tcp_port.setRange(1, 65535)
        self.labview_tcp_port.setValue(5001)
        self.labview_tcp_connect_button = QPushButton("KẾT NỐI")
        self.labview_tcp_disconnect_button = QPushButton("NGẮT KẾT NỐI")
        self.labview_tcp_status = QLabel("Chưa cấu hình kết nối")
        form.addWidget(QLabel("IP máy chạy LabVIEW:"), 0, 0)
        form.addWidget(self.labview_ip, 0, 1)
        form.addWidget(QLabel("Cổng relay trên máy LabVIEW:"), 1, 0)
        form.addWidget(self.labview_tcp_port, 1, 1)
        form.addWidget(self.labview_tcp_connect_button, 2, 0)
        form.addWidget(self.labview_tcp_disconnect_button, 2, 1)
        form.addWidget(self.labview_tcp_status, 3, 0, 1, 2)
        self.labview_tcp_connect_button.clicked.connect(self.connect_labview_tcp)
        self.labview_tcp_disconnect_button.clicked.connect(self.disconnect_labview_tcp)
        layout.addWidget(box)
        layout.addWidget(QLabel(
            "Mở VI TCP Server cổng 5000 và relay trên máy LabVIEW cổng 5001 trước, sau đó nhấn KẾT NỐI. "
            "Tab mặc định dùng IP máy LabVIEW trong mạng LAN 192.168.100.102:5001; relay chuyển tiếp nội bộ tới 127.0.0.1:5000. "
            "Robot gửi JSON UTF-8 mỗi 0,5 giây, "
            "kết thúc bằng CRLF và chỉ gồm target_station, confidence. Đèn trạm chỉ báo sáng sau khi Nav2 "
            "xác nhận đã đến; confidence là 1.0 khi đã tới A/B/C và 0.0 khi chưa xác nhận. "
            "TCP chỉ gửi trạng thái, không nhận lệnh điều khiển robot."
        ))
        layout.addStretch(1)
        return page

    def connect_labview_tcp(self) -> None:
        host = self.labview_ip.text().strip()
        if not host:
            self.labview_tcp_status.setText("Nhập IP máy LabVIEW trước khi kết nối.")
            return
        self.ros.configure_labview_tcp(host, self.labview_tcp_port.value(), True)
        self.labview_tcp_status.setText(f"Đang kết nối tới {host}:{self.labview_tcp_port.value()}…")

    def disconnect_labview_tcp(self) -> None:
        self.ros.configure_labview_tcp(enabled=False)
        self.labview_tcp_status.setText("Đã yêu cầu ngắt TCP.")

    def update_labview_tcp_status(self, payload: Dict) -> None:
        status = str(payload.get("status", "unknown")).upper()
        detail = payload.get("detail", "")
        self.labview_tcp_status.setText(f"TCP LabVIEW: {status}" + (f" — {detail}" if detail else ""))
        # Keep the "Cửa sổ 3D" button in sync when the operator closes the
        # window by hand instead of using the button.
        self.rviz_3d_timer = QTimer(self)
        self.rviz_3d_timer.setInterval(1500)
        self.rviz_3d_timer.timeout.connect(self._refresh_rviz_3d_button)
        self.rviz_3d_timer.start()
        QApplication.instance().installEventFilter(self)

    def build_header(self) -> QWidget:
        box = QGroupBox("Trạng thái hệ thống")
        layout = QHBoxLayout(box)
        self.esp_status = QLabel("ESP32: OFFLINE")
        self.stm_status = QLabel("STM32: OFFLINE")
        self.core_status = QLabel("LÕI ROBOT: OFFLINE")
        self.mode_status = QLabel("MODE: STOP")
        for label in (self.esp_status, self.stm_status, self.core_status, self.mode_status):
            label.setMinimumWidth(170)
            label.setStyleSheet("font-weight:600; padding:7px; background:#392f2f; border-radius:5px")
            layout.addWidget(label)
        layout.addStretch()
        for text, mode, color in (
            ("DỪNG KHẨN", "STOP", "#b71c1c"),
            ("ĐIỀU KHIỂN", "MANUAL", "#1565c0"),
            ("ĐIỀU KHIỂN MIT", "MIT", "#6a1b9a"),
            ("TỰ HÀNH", "AUTO", "#2e7d32"),
            ("ĐIỀU HƯỚNG (NAV2)", "NAV", "#ef6c00"),
        ):
            button = QPushButton(text)
            button.setMinimumHeight(42)
            button.setStyleSheet(f"font-weight:700; background:{color}; color:white")
            button.clicked.connect(lambda _checked=False, value=mode: self.request_control_mode(value))
            layout.addWidget(button)
        return box

    def build_overview(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)

        left_stack_widget = QWidget()
        left_stack = QVBoxLayout(left_stack_widget)
        left_stack.setContentsMargins(0, 0, 0, 0)
        camera_box = QGroupBox("Camera realtime — HTTP trực tiếp qua Wi‑Fi (không DDS)")
        camera_layout = QVBoxLayout(camera_box)
        self.camera_label = QLabel("Đang kết nối camera…")
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setMinimumSize(220, 150)
        self.camera_label.setMaximumHeight(190)
        self.camera_label.setStyleSheet("background:#111; color:#aaa")
        camera_layout.addWidget(self.camera_label, 1)
        self.camera_status_label = QLabel("Camera tự mở khi app khởi động; ảnh đi Wi‑Fi trực tiếp.")
        self.camera_status_label.setStyleSheet("color:#666")
        camera_layout.addWidget(self.camera_status_label)
        fusion_controls = QHBoxLayout()
        self.fusion_checkbox = QCheckBox("Hiển thị điểm LiDAR lên ảnh")
        self.fusion_checkbox.setChecked(False)
        self.fusion_checkbox.toggled.connect(self._on_fusion_toggled)
        fusion_controls.addWidget(self.fusion_checkbox)
        self.fusion_status_label = QLabel("FUSION_OFF")
        self.fusion_status_label.setWordWrap(True)
        self.fusion_status_label.setStyleSheet("color:#666")
        fusion_controls.addWidget(self.fusion_status_label, 1)
        self.save_calibration_frame_button = QPushButton("Lưu ảnh calibration")
        self.save_calibration_frame_button.clicked.connect(self.save_camera_calibration_frame)
        fusion_controls.addWidget(self.save_calibration_frame_button)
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
        camera_controls.addStretch()
        camera_layout.addLayout(camera_controls)
        left_stack.addWidget(camera_box, 1)

        ground_box = QGroupBox("Tọa độ mặt đất — quỹ đạo và hướng robot")
        ground_layout = QVBoxLayout(ground_box)
        self.ground_plot = GroundPlot()
        ground_layout.addWidget(self.ground_plot, 1)
        ground_hint = QLabel(
            "Tọa độ và yaw lấy trực tiếp từ pose ROS trong frame map; nếu AMCL/SLAM chưa định vị, "
            "màn hình sẽ báo chưa có pose thay vì hiển thị tọa độ giả."
        )
        ground_hint.setStyleSheet("color:#9aabb5; font-size:11px")
        ground_layout.addWidget(ground_hint)
        left_stack.addWidget(ground_box, 2)
        layout.addWidget(left_stack_widget, 3)

        map_box = QGroupBox("Bản đồ chuẩn hóa & route graph Nav2")
        map_layout = QVBoxLayout(map_box)
        self.route_map_view = RouteMapView()
        self.route_map_view.hide()
        map_layout.addWidget(self.route_map_view, 1)
        map_hint = QLabel(
            "Bản đồ chuẩn hóa hiện ngay khi AMCL nạp đúng map; có thể đánh dấu/lưu điểm "
            "trước khi bật Nav2. Chỉ nút ĐI TỚI ĐIỂM hoặc TUYẾN LẶP mới gửi goal cho Nav2."
        )
        map_hint.setStyleSheet("color:#bdbdbd; font-size:11px")
        map_layout.addWidget(map_hint)
        self.normalized_map_status = QLabel(
            "Chờ AMCL nạp bản đồ chuẩn hóa"
        )
        self.normalized_map_status.setStyleSheet("color:#607d8b; font-size:10px")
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
        self.overview_destination_name.setPlaceholderText("Station A / Station B / Station C")
        self.overview_destination_name.setToolTip(
            "Để LabVIEW nhận diện đèn và tọa độ trạm, hãy đặt đúng Station A, Station B hoặc Station C."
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
        self.go_to_destination_button.setStyleSheet("font-weight:700; background:#00838f; color:white")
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
        mark_actions.addWidget(clear_goal_mark)
        mark_actions.addWidget(delete_destination)
        mark_actions.addWidget(clear_route_marks)
        mark_actions.addStretch()
        map_layout.addLayout(mark_actions)
        delivery_loop_row = QHBoxLayout()
        delivery_loop_row.addWidget(QLabel("Số vòng qua các điểm đã lưu (0 = vô hạn):"))
        self.delivery_loop_count = QSpinBox()
        self.delivery_loop_count.setRange(0, 9999)
        self.delivery_loop_count.setValue(1)
        self.delivery_loop_count.setToolTip("Một vòng là robot lần lượt ghé mọi điểm đến đang lưu trên bản đồ chuẩn hóa.")
        delivery_loop_row.addWidget(self.delivery_loop_count)
        self.start_delivery_loop_button = QPushButton("BẮT ĐẦU TUYẾN LẶP")
        self.start_delivery_loop_button.clicked.connect(self.start_delivery_loop)
        self.stop_delivery_loop_button = QPushButton("DỪNG TUYẾN LẶP")
        self.stop_delivery_loop_button.clicked.connect(self.stop_delivery_loop)
        self.stop_delivery_loop_button.setEnabled(False)
        delivery_loop_row.addWidget(self.start_delivery_loop_button)
        delivery_loop_row.addWidget(self.stop_delivery_loop_button)
        map_layout.addLayout(delivery_loop_row)
        self.route_map_view.destination_selected.connect(self.set_overview_goal_from_map)
        layout.addWidget(map_box, 4)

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
        right_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        right_scroll.setMinimumWidth(370)
        right_scroll.setWidget(right_widget)
        layout.addWidget(right_scroll, 2)
        return page

    def build_imu_panel(self) -> QWidget:
        box = QGroupBox("MPU6050 GY-521 — IMU realtime")
        layout = QGridLayout(box)
        self.imu_status = QLabel("OFFLINE")
        self.imu_status.setAlignment(Qt.AlignCenter)
        self.imu_status.setStyleSheet(
            "font-weight:700; padding:5px; background:#5d1f1f; border-radius:4px"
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
            "font-weight:700; padding:5px; background:#37474f; border-radius:4px; color:white"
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
        note.setStyleSheet("color:#bdbdbd; font-size:11px")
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
            "Giới hạn PWM thủ công 140–255 áp dụng cho tay cầm và phím điều khiển; "
            "Nav2 vẫn có sàn riêng 120; tốc độ hiển thị là ước tính lý thuyết khi bánh không trượt."
        )
        pwm_note.setWordWrap(True)
        pwm_note.setStyleSheet("color:#c8d3dc; font-size:12px")
        layout.addWidget(pwm_note)

        auto_header = QHBoxLayout()
        auto_header.addWidget(QLabel("PWM tự hành (AUTO):"))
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
            "font-family:monospace; font-weight:600; padding:6px; background:#25313a; border-radius:4px"
        )
        layout.addWidget(self.ik_wheel_rpm, 4, 0, 1, 2)
        self.ik_dynamic_model = QLabel()
        self.ik_dynamic_model.setAlignment(Qt.AlignCenter)
        self.ik_dynamic_model.setWordWrap(True)
        layout.addWidget(self.ik_dynamic_model, 5, 0, 1, 2)

        run_button = QPushButton("Giữ để chạy động học nghịch")
        run_button.setStyleSheet("font-weight:700; background:#1565c0; color:white")
        run_button.pressed.connect(self.start_inverse_kinematics)
        run_button.released.connect(self.stop_motion)
        stop_button = QPushButton("DỪNG IK")
        stop_button.setStyleSheet("font-weight:700; background:#b71c1c; color:white")
        stop_button.clicked.connect(self.stop_motion)
        auto_button = QPushButton("CHẠY TỰ ĐỘNG (không cần giữ)")
        auto_button.setStyleSheet("font-weight:700; background:#2e7d32; color:white")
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
        note.setStyleSheet("color:#bdbdbd; font-size:11px")
        layout.addWidget(note, 8, 0, 1, 2)

        goal_box = QGroupBox("Đi tới goal theo odometry (Nav2 khép kín)")
        goal_layout = QGridLayout(goal_box)
        self.ik_goal_distance = self.make_float(0.05, 20.0, 2.0, 2, " m")
        self.ik_goal_bearing = self.make_float(-180.0, 180.0, 0.0, 1, "°")
        goal_layout.addWidget(QLabel("Quãng đường tương đối"), 0, 0)
        goal_layout.addWidget(self.ik_goal_distance, 0, 1)
        goal_layout.addWidget(QLabel("Hướng so với đầu xe (+ trái)"), 1, 0)
        goal_layout.addWidget(self.ik_goal_bearing, 1, 1)
        relative_goal_button = QPushButton("ĐI ĐẾN GOAL")
        relative_goal_button.setStyleSheet("font-weight:700; background:#00838f; color:white")
        relative_goal_button.clicked.connect(self.send_ik_relative_goal)
        cancel_goal_button = QPushButton("HUỶ GOAL")
        cancel_goal_button.clicked.connect(self.ros.cancel_navigation)
        goal_layout.addWidget(relative_goal_button, 2, 0)
        goal_layout.addWidget(cancel_goal_button, 2, 1)
        goal_hint = QLabel(
            "Tạo goal theo vị trí hiện tại trong map; Nav2 dùng odometry/TF để điều hướng và dừng. "
            "Cần bật Nav2 và có định vị map→base_footprint."
        )
        goal_hint.setWordWrap(True)
        goal_hint.setStyleSheet("color:#bdbdbd; font-size:11px")
        goal_layout.addWidget(goal_hint, 3, 0, 1, 2)
        layout.addWidget(goal_box, 9, 0, 1, 2)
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

    def send_ik_relative_goal(self) -> None:
        """Ask Nav2 to move a measured distance from the robot's current pose."""
        if not self._launch_alive("navigation"):
            QMessageBox.warning(
                self, "Chưa bật Nav2",
                "Hãy bật Nav2 và định vị robot trên map trước khi gửi goal theo quãng đường.",
            )
            return
        self.stop_motion()
        self.set_mode("NAV")
        accepted = self.ros.navigate_relative(
            self.ik_goal_distance.value(),
            math.radians(self.ik_goal_bearing.value()),
        )
        if accepted:
            self.statusBar().showMessage(
                f"Đã gửi Nav2 goal cách {self.ik_goal_distance.value():.2f} m "
                f"theo hướng {self.ik_goal_bearing.value():+.1f}°.",
                7000,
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
        estimated_rpm = max_rpm * float(value) / 255.0
        estimated_mps = rpm_to_mps(estimated_rpm, wheel_radius_m)
        self.pwm_value.setText(
            f"{value}  (~{estimated_rpm:.1f} RPM; {estimated_mps:.3f} m/s)"
        )
        self.ros.set_manual_pwm_limit(int(value))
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
        layout.addWidget(self.wheel_table)
        note = QLabel(
            "Góc encoder là góc tích lũy của bánh sau hộp số. RPM đặt/PWM lấy từ STM32; "
            "RPM đo và encoder lấy từ ESP32. Cần hiệu chỉnh ENCDIR trước khi bật PID."
        )
        note.setWordWrap(True)
        layout.addWidget(note)
        reset_row = QHBoxLayout()
        reset_button = QPushButton("Reset bộ đếm encoder về 0")
        reset_button.setStyleSheet("font-weight:600; background:#8a6d00; color:white")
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
        save_cpr_button.setStyleSheet("font-weight:600; background:#1565c0; color:white")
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
        for key, label, low, high, value, decimals, suffix in specs:
            field = self.make_float(low, high, value, decimals, suffix)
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
        warning.setStyleSheet("background:#5d4815; padding:10px; border-radius:5px")
        layout.addWidget(warning)
        apply_button = QPushButton("Áp dụng thông số cho ESP32, STM32 và bộ điều khiển laptop")
        apply_button.clicked.connect(self.apply_vehicle)
        layout.addWidget(apply_button)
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
        save_wheel_pid.setStyleSheet("font-weight:700; background:#1565c0; color:white")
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

        correction_box = QGroupBox("Vòng hiệu chỉnh tự động (heading-hold IMU & trim tự học)")
        correction_layout = QVBoxLayout(correction_box)
        self.correction_status = QLabel("Chưa nhận trạng thái từ lõi robot")
        self.correction_status.setWordWrap(True)
        self.correction_status.setStyleSheet(
            "font-family:monospace; padding:6px; background:#263238; color:#eceff1; border-radius:4px"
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


    def build_slam_nav2(self) -> QWidget:
        """Tab cấu hình SLAM (slam_toolbox) và Nav2 costmap.

        Giá trị mặc định là hệ số đã đo trên robot mecanum này;
        người dùng có thể chỉnh rồi bấm Lưu để ghi vào
        config/robot.yaml.
        """
        content = QWidget()
        layout = QVBoxLayout(content)

        # ---------------- SLAM Toolbox ----------------
        slam_box = QGroupBox("SLAM Toolbox (slam_toolbox)")
        slam_layout = QGridLayout(slam_box)
        slam_layout.setColumnStretch(2, 1)

        slam_fields: Dict[str, QDoubleSpinBox] = {}
        slam_params = (
            ("resolution", "Độ phân giải bản đồ (m/pixel)", 0.05, 0.01, 0.5, " m", 3),
            ("max_laser_distance", "Khoảng cách lidar tối đa dùng (m)", 8.0, 1.0, 20.0, " m", 1),
            ("minimum_travel_distance", "Khoảng cách robot di chuyển mới cập nhật bản đồ (m)", 0.1, 0.01, 1.0, " m", 3),
            ("transform_tolerance", "Dung sai TF giữa các frame (s)", 0.5, 0.01, 5.0, " s", 3),
        )
        for row, (key, label, default, mn, mx, suffix, dec) in enumerate(slam_params):
            slam_layout.addWidget(QLabel(f"<b>{label}</b>"), row, 0)
            field = QDoubleSpinBox()
            field.setRange(mn, mx)
            field.setDecimals(dec)
            field.setValue(default)
            field.setSuffix(suffix)
            field.setKeyboardTracking(False)
            slam_fields[key] = field
            slam_layout.addWidget(field, row, 1)
            slam_layout.addWidget(QLabel(f"mặc định: {default}{suffix}"), row, 2)

        slam_layout.addWidget(
            QLabel(
                "<b>Giải thích:</b> <br>"
                "• <b>Resolution:</b> nhỏ hơn = bản đồ chi tiết hơn nhưng tốn bộ nhớ hơn.<br>"
                "• <b>Max laser distance:</b> cắt bớt quét quá xa để tránh nhiễu xa.<br>"
                "• <b>Min travel distance:</b> robot phải di chuyển ít nhất khoảng này mới cập nhật bản đồ.<br>"
                "• <b>Transform tolerance:</b> cho phép TF chậm hơn một chút trước khi bị coi là lỗi."
            ),
            len(slam_params), 0, 1, 3,
        )
        layout.addWidget(slam_box)

        # ---------------- Nav2 / Costmap ----------------
        nav_box = QGroupBox("Nav2 / Costmap (tránh vật cản & bản đồ chi phí)")
        nav_layout = QGridLayout(nav_box)
        nav_layout.setColumnStretch(2, 1)

        nav_fields: Dict[str, QDoubleSpinBox] = {}
        nav_params = (
            ("inflation_radius", "Bán kính inflation quanh vật cản (m)", 0.35, 0.16, 0.50, " m", 2),
            ("cost_scaling_factor", "Hệ số suy giảm chi phí inflation", 4.0, 0.5, 30.0, "", 1),
            ("obstacle_max_range", "Tầm phát hiện vật cản LiDAR (m)", 4.5, 0.5, 10.0, " m", 1),
            ("raytrace_max_range", "Tầm xóa dấu vật cản bằng tia LiDAR (m)", 5.0, 0.5, 10.0, " m", 1),
            ("footprint_margin", "Khoảng hở an toàn quanh thân robot (m)", 0.02, 0.0, 0.10, " m", 2),
            ("local_update_frequency", "Tần suất costmap cục bộ (Hz)", 5.0, 1.0, 20.0, " Hz", 1),
            ("global_update_frequency", "Tần suất costmap toàn cục (Hz)", 1.0, 0.2, 10.0, " Hz", 1),
        )
        for row, (key, label, default, mn, mx, suffix, dec) in enumerate(nav_params):
            nav_layout.addWidget(QLabel(f"<b>{label}</b>"), row, 0)
            field = QDoubleSpinBox()
            field.setRange(mn, mx)
            field.setDecimals(dec)
            field.setValue(default)
            field.setSuffix(suffix)
            field.setKeyboardTracking(False)
            if key == "inflation_radius":
                field.setToolTip("Không đặt thấp hơn 0,16 m: đó là bán kính nội tiếp footprint robot. Mặc định 0,20 m thêm 0,04 m vùng chi phí mềm; va chạm vẫn được kiểm tra theo toàn footprint.")
            elif key == "cost_scaling_factor":
                field.setToolTip("Giảm hệ số để chi phí mềm kéo dài ra xa vật cản; tăng hệ số làm gradient hẹp hơn.")
            elif key == "footprint_margin":
                field.setToolTip("Nới footprint hình chữ nhật theo mỗi cạnh. Thân CAD 0.36 × 0.26 m; mặc định cộng 0.02 m mỗi bên.")
            nav_fields[key] = field
            nav_layout.addWidget(field, row, 1)
            nav_layout.addWidget(QLabel(f"mặc định: {default}{suffix}"), row, 2)

        nav_layout.addWidget(
            QLabel(
                "<b>Giải thích:</b> <br>"
                "• <b>Inflation:</b> tối thiểu 0,16 m theo bán kính nội tiếp footprint; hệ số suy giảm lớn hơn làm vùng chi phí mềm hẹp hơn. Va chạm theo toàn footprint vẫn bị chặn.<br>"
                "• <b>Nguồn costmap:</b> global costmap kết hợp map tĩnh với LiDAR; local costmap và Collision Monitor cũng dùng LiDAR để tránh vật cản động.<br>"
                "• <b>Hệ số suy giảm:</b> giá trị nhỏ giữ chi phí cao xa vật cản hơn; costmap động giữ dấu scan 0,25 giây để lọc nhiễu một khung hình.<br>"
                "• <b>Tầm phát hiện:</b> khoảng cách LiDAR được dùng để đánh dấu vật cản.<br>"
                "• <b>Tầm raytrace:</b> khoảng cách dùng tia LiDAR để cập nhật vùng trống; cần lớn hơn tầm phát hiện.<br>"
                "• <b>Footprint:</b> hình chữ nhật theo kích thước thân xe cộng khoảng hở an toàn; dùng để kiểm tra va chạm toàn thân robot.<br>"
                "• Các giá trị này được ghi trực tiếp vào costmap Nav2; cần khởi động lại Nav2 để áp dụng."
            ),
            len(nav_params), 0, 1, 3,
        )
        layout.addWidget(nav_box)

        # ---------------- Nav2 / Path smoother ----------------
        smoother_box = QGroupBox("Nav2 / Smoother (làm mượt đường trước khi robot bám tuyến)")
        smoother_layout = QGridLayout(smoother_box)
        smoother_fields = {}
        for row, (key, label, default, minimum, maximum, decimals) in enumerate((
            ("tolerance", "Sai số hội tụ", 0.0001, 0.000001, 0.1, 6),
        )):
            smoother_layout.addWidget(QLabel(f"<b>{label}</b>"), row, 0)
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setDecimals(decimals)
            field.setValue(default)
            field.setKeyboardTracking(False)
            field.setToolTip("Ngưỡng thay đổi tối thiểu giữa hai lần làm mượt; giá trị nhỏ hơn làm hội tụ kỹ hơn và tốn thêm CPU.")
            smoother_fields[key] = field
            smoother_layout.addWidget(field, row, 1)
        smoother_layout.addWidget(QLabel("Số vòng lặp tối đa"), 1, 0)
        smoother_iterations = QSpinBox()
        smoother_iterations.setRange(1, 5000)
        smoother_iterations.setValue(1000)
        smoother_iterations.setToolTip("Giới hạn thời gian tính; tăng quá cao có thể làm Nav2 chậm trên máy tính yếu.")
        smoother_layout.addWidget(smoother_iterations, 1, 1)
        smoother_refinement = QCheckBox("Tinh chỉnh lần cuối để giảm gấp khúc")
        smoother_refinement.setChecked(True)
        smoother_layout.addWidget(smoother_refinement, 2, 0, 1, 2)
        smoother_layout.addWidget(QLabel(
            "SimpleSmoother được gọi trong behavior tree cho cả NavigateToPose và tuyến nhiều điểm. "
            "Đường sau làm mượt vẫn được kiểm tra bằng controller/costmap."
        ), 3, 0, 1, 3)
        layout.addWidget(smoother_box)

        # ---------------- Nav2 / Behaviors & recovery ----------------
        behavior_box = QGroupBox("Nav2 / Behaviors (hành vi và phục hồi có giới hạn)")
        behavior_layout = QGridLayout(behavior_box)
        behavior_fields = {}
        behavior_specs = (
            ("cycle_frequency", "Tần suất kiểm tra hành vi", 10.0, 1.0, 30.0, " Hz", 1),
            ("simulate_ahead_time", "Thời gian mô phỏng va chạm phía trước", 2.0, 0.5, 5.0, " s", 1),
            ("max_rotational_vel", "Tốc độ quay tối đa khi phục hồi", 1.0, 0.1, 1.5, " rad/s", 2),
            ("min_rotational_vel", "Tốc độ quay tối thiểu khi phục hồi", 0.55, 0.05, 0.8, " rad/s", 2),
            ("rotational_acc_lim", "Gia tốc góc khi phục hồi", 3.2, 0.1, 5.0, " rad/s²", 1),
        )
        for row, (key, label, default, minimum, maximum, suffix, decimals) in enumerate(behavior_specs):
            behavior_layout.addWidget(QLabel(f"<b>{label}</b>"), row, 0)
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setDecimals(decimals)
            field.setValue(default)
            field.setSuffix(suffix)
            field.setKeyboardTracking(False)
            behavior_fields[key] = field
            behavior_layout.addWidget(field, row, 1)
        recovery_row = len(behavior_specs)
        behavior_layout.addWidget(QLabel("Số vòng phục hồi tối đa"), recovery_row, 0)
        recovery_retries = QSpinBox()
        recovery_retries.setRange(1, 4)
        recovery_retries.setValue(3)
        behavior_layout.addWidget(recovery_retries, recovery_row, 1)
        recovery_fields = {"recovery_retries": recovery_retries}
        for offset, (key, label, default, minimum, maximum, suffix, decimals) in enumerate((
            ("backup_distance", "Quãng lùi phục hồi", 0.20, 0.05, 0.30, " m", 2),
            ("backup_speed", "Tốc độ lùi phục hồi", 0.08, 0.02, 0.10, " m/s", 2),
            ("spin_distance", "Góc quay phục hồi", 0.78, 0.35, 1.57, " rad", 2),
            ("wait_duration", "Thời gian chờ giữa lần thử", 1.5, 0.5, 3.0, " s", 1),
        ), start=1):
            row = recovery_row + offset
            behavior_layout.addWidget(QLabel(label), row, 0)
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setDecimals(decimals)
            field.setValue(default)
            field.setSuffix(suffix)
            recovery_fields[key] = field
            behavior_layout.addWidget(field, row, 1)
        behavior_layout.addWidget(QLabel(
            "Cây phục hồi thử xóa costmap, lùi ngắn, quay một phần vòng rồi chờ ngắn; "
            "giới hạn số lần thử để dừng an toàn nếu robot vẫn không tiến triển. "
            "Các thông số mới áp dụng sau khi khởi động lại Nav2."
        ), recovery_row + 5, 0, 1, 3)
        layout.addWidget(behavior_box)

        # ---------------- Nút lưu / nạp lại ----------------
        btn_box = QHBoxLayout()
        btn_save = QPushButton("Lưu cấu hình SLAM/Nav2 đang dùng")
        btn_save.setStyleSheet("font-weight:700; background:#1565c0; color:white")
        btn_save.setMinimumHeight(40)
        btn_load = QPushButton("Nạp lại cấu hình đang dùng")
        btn_load.setMinimumHeight(40)
        btn_box.addWidget(btn_save)
        btn_box.addWidget(btn_load)
        btn_box.addStretch()
        layout.addLayout(btn_box)

        self.slam_fields = slam_fields
        self.nav_fields = nav_fields
        self.smoother_fields = smoother_fields
        self.smoother_iterations = smoother_iterations
        self.smoother_refinement = smoother_refinement
        self.behavior_fields = behavior_fields
        self.recovery_fields = recovery_fields
        self.btn_save_lidar_nav2 = btn_save
        self.btn_load_lidar_nav2 = btn_load
        self.btn_save_lidar_nav2.clicked.connect(self.save_slam_nav2_config)
        self.btn_load_lidar_nav2.clicked.connect(self.load_slam_nav2_config)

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
        apply_pwm.setStyleSheet("font-weight:700; background:#ef6c00; color:white")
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
        apply_speed.setStyleSheet("font-weight:700; background:#2e7d32; color:white")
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
            "font-family:monospace; padding:6px; background:#263238; color:#eceff1; border-radius:4px"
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
        if mode not in ("STOP", "MANUAL", "MIT", "AUTO", "NAV"):
            return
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
            if mode in ("MANUAL", "MIT", "AUTO", "NAV"):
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
        if mode != "NAV" and self._launch_alive("navigation"):
            self._stop_nav2_process()
        if mode != "STOP":
            self.ros.send_command("both", f"MODE,{mode}")
            self.ros.set_control_mode(mode)
            self.ros.set_mit_enabled(mode == "MIT")
        self.mode = mode
        self.mode_status.setText(f"MODE: {mode}")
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
        pwm_scale = (
            self.pwm_slider.value() / 255.0
            if hasattr(self, "pwm_slider") else 120.0 / 255.0
        )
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
        if str(mode).upper() == "NAV":
            self.start_nav2()
        else:
            self.set_mode(mode)

    def on_nav_speed_changed(self, percent: int) -> None:
        """Update the Nav2 command speed limit without changing manual drive."""
        self.nav_speed_value.setText(f"{int(percent)}%")
        self.ros.set_nav_speed_scale(percent)
        self.update_nav_speed_summary()

    def on_nav_pwm_changed(self, pwm: int) -> None:
        """Set the PWM ceiling for Nav2 only; manual motor commands are separate."""
        value = max(NAV_PWM_OPERATIONAL_MIN, min(255, int(pwm)))
        self.nav_pwm_value.setText(f"{value}/255")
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
        scale = (self.nav_speed_slider.value() / 100.0) * pwm_scale
        xy = self.nav_speed_xy.value() * scale
        lateral = self.nav_speed_lateral.value() * scale
        rotation = self.nav_speed_rotation.value() * scale
        self.nav_speed_effective.setText(
            f"Đang áp dụng tối đa: tịnh tiến {xy:.2f} m/s  ·  "
            f"ngang {lateral:.2f} m/s  ·  quay {rotation:.2f} rad/s"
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

    def apply_vehicle(self) -> None:
        f = self.vehicle_fields
        command = "VEH,{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}".format(
            f["wheel_diameter_mm"].value(), f["wheelbase_mm"].value(),
            f["track_width_mm"].value(), f["encoder_ppr"].value(),
            f["gear_ratio"].value(), f["max_rpm"].value())
        self.ros.send_command("both", command)
        self.update_manual_pwm_label(self.pwm_slider.value())
        self.update_inverse_kinematics_preview()
        self.statusBar().showMessage("Đã áp dụng VEH; odometry trên laptop dùng thông số mới ngay lập tức.", 7000)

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
        label.setText(f"{name}: {'ONLINE' if connected else 'OFFLINE'}")
        color = "#1b5e20" if connected else "#5d1f1f"
        self._apply_status_style(
            label, color, f"font-weight:600; padding:7px; background:{color}; border-radius:5px"
        )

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
                    f"font-size:20px; font-weight:600; padding:4px; background:{color}; border-radius:4px",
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
        target = self.camera_label.size()
        if target.width() > 1 and target.height() > 1:
            image = image.scaled(target, Qt.KeepAspectRatio, Qt.FastTransformation)
        self.camera_label.setText("")
        self.camera_label.setPixmap(QPixmap.fromImage(image))

    def _refresh_camera_frame(self) -> None:
        if self.camera_stream is None:
            return
        image = self.camera_stream.take_latest_frame()
        if image is not None:
            if self.fusion_checkbox.isChecked() and self._fusion_overlay_image is not None:
                self.update_camera(self._fusion_overlay_image)
            else:
                self.update_camera(image)

    def _on_fusion_toggled(self, enabled: bool) -> None:
        if hasattr(self, "fusion_worker"):
            if enabled:
                self.fusion_worker.enabled_event.set()
            else:
                self.fusion_worker.enabled_event.clear()
        self._fusion_overlay_image = None
        if hasattr(self, "fusion_status_label"):
            self.fusion_status_label.setText("Đang chờ calibration và cảm biến" if enabled else "FUSION_OFF")

    def update_fusion_overlay(self, image: QImage, status: dict) -> None:
        state = status.get("status", "UNKNOWN")
        if not image.isNull():
            self._fusion_overlay_image = image.copy()
            if self.fusion_checkbox.isChecked():
                self.update_camera(self._fusion_overlay_image)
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

    def save_camera_calibration_frame(self) -> None:
        stream = self.camera_stream
        sample = stream.latest_frame_snapshot() if stream is not None else None
        if sample is None:
            self.fusion_status_label.setText("Không có frame camera để lưu")
            return
        folder = Path.home() / "mecanum_camera_calibration"
        folder.mkdir(parents=True, exist_ok=True)
        self._fusion_frame_count += 1
        path = folder / f"frame_{time.time_ns()}_{self._fusion_frame_count:03d}.png"
        if not sample[0].save(str(path), "PNG"):
            self.fusion_status_label.setText("Không lưu được ảnh calibration")
            return
        self.fusion_status_label.setText(
            f"Đã lưu {path.name} ({sample[0].width()}×{sample[0].height()}); "
            "di chuyển checkerboard trước mỗi lần chụp"
        )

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
        self.camera_status_label.setStyleSheet(f"color:{color}; font-weight:600")
        self.camera_status_label.setText(message)
        if not connected:
            self.camera_label.clear()
            self.camera_label.setText(message)

    def update_pose(self, pose: dict) -> None:
        if pose.get("frame_id") == "map":
            self.map_pose_received = True
            self.map_pose_last_received = time.monotonic()
            self.latest_map_pose = (pose["x"], pose["y"], pose["theta"])
            self.ground_plot.set_pose(pose["x"], pose["y"], pose["theta"])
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

    def _refresh_normalized_map_visibility(self) -> None:
        """Show the selected normalized map as soon as AMCL loads that map.

        Point editing is independent of Nav2 startup and costmap subscriptions;
        only sending a navigation goal requires the Nav2 action server.
        """
        if not hasattr(self, "route_map_view"):
            return
        selected_amcl = self.amcl_map_combo.currentData() if hasattr(self, "amcl_map_combo") else None
        selected_nav = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        localization_map = getattr(self, "localization_map", None)
        same_map = bool(
            selected_amcl and selected_nav and localization_map
            and Path(str(selected_amcl)).resolve() == Path(str(localization_map)).resolve()
            and Path(str(selected_nav)).resolve() == Path(str(localization_map)).resolve()
        )
        map_loaded = (
            self._launch_alive("localization")
            and same_map
        )
        self.route_map_view.setVisible(map_loaded)
        if not map_loaded:
            self.route_map_view.robot_pose = None
            self.route_map_view.global_costmap = None
            self.route_map_view.global_plan = []
            if self._launch_alive("localization") and localization_map:
                self.normalized_map_status.setText(
                    "AMCL đang dùng bản đồ khác lựa chọn hiện tại; hãy chọn đúng map đã nạp."
                )
            else:
                self.normalized_map_status.setText(
                    "Chọn bản đồ và bật AMCL để mở bản đồ chuẩn hóa, đánh dấu/lưu điểm."
                )
            return

        loaded_path = getattr(self.route_map_view, "map_path", None)
        if loaded_path is None or Path(loaded_path).resolve() != Path(str(localization_map)).resolve():
            self.load_overview_map(str(localization_map))
        pose_is_fresh = self._has_fresh_map_pose()
        self.route_map_view.robot_pose = self.latest_map_pose if pose_is_fresh else None
        nav_ready = self._launch_alive("navigation") and self.nav2_action_ready
        if not nav_ready:
            # Do not leave a stale overlay from a previous Nav2 session over
            # the map while the operator is preparing named destinations.
            self.route_map_view.global_costmap = None
            self.route_map_view.global_plan = []
        costmap = self.route_map_view.global_costmap if nav_ready else None
        if nav_ready and costmap:
            lethal = sum(1 for value in costmap["data"] if value >= 99)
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

    def update_global_costmap(self, grid: dict) -> None:
        if not hasattr(self, "route_map_view") or grid.get("frame_id") != "map":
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
            f"font-weight:700; padding:5px; background:{color}; border-radius:4px",
        )

    def update_imu(self, data: dict) -> None:
        self.set_imu_connection(True)
        self.imu_rate.setText(f"{float(data.get('rate_hz', 0.0)):.1f} Hz")
        self.imu_accel.setText(
            "X trước {ax:+.2f}   Y trái {ay:+.2f}   Z lên {az:+.2f} m/s²".format(**data)
        )
        self.ground_plot.set_imu_acceleration(data["ax"], data["ay"])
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
        self.ground_plot.clear_path()
        self.statusBar().showMessage("Đã reset odom + EKF về gốc tọa độ.", 4000)

    # ------------------------------------------------------------------
    # Mapping / localisation / navigation tab
    # ------------------------------------------------------------------
    def _map_directory(self) -> Path:
        directory = Path.home() / "maps"
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    def _map_basename(self) -> str:
        name = self.map_name.text().strip()
        safe = "".join(ch for ch in name if ch.isalnum() or ch in ("_", "-"))
        return safe or "mecanum_map"

    def refresh_saved_maps(
        self,
        preferred_path: Optional[Path] = None,
        *,
        reset_resume_selection: bool = False,
    ) -> None:
        """Populate both selectors from saved map YAML files in ~/maps."""
        if not hasattr(self, "amcl_map_combo"):
            return
        maps = sorted(self._map_directory().glob("*.yaml"), key=lambda p: p.name.lower())
        preferred = str(preferred_path.resolve()) if preferred_path else None
        # On a fresh dashboard launch there is no persisted selector state.
        # Select the most recently saved map so AMCL/Nav2 do not silently fall
        # back to the legacy mecanum_map when a newer map is available.
        newest_map = max(maps, key=lambda path: path.stat().st_mtime, default=None)
        default_selection = str(newest_map.resolve()) if newest_map else None
        for combo in (self.amcl_map_combo, self.nav_map_combo):
            combo.blockSignals(True)
            combo.clear()
            combo.addItem("-- Chọn bản đồ --", "")
            for map_file in maps:
                combo.addItem(map_file.stem, str(map_file.resolve()))
            selected = preferred or default_selection
            if selected:
                idx = combo.findData(selected)
                if idx >= 0:
                    combo.setCurrentIndex(idx)
            combo.blockSignals(False)
        if hasattr(self, "route_map_view"):
            self.load_overview_map(self.nav_map_combo.currentData())
            self.load_overview_destinations(self.nav_map_combo.currentData())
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
        if candidate.suffix in {".yaml", ".pgm", ".posegraph", ".data"}:
            base = Path(str(candidate)[: -len(candidate.suffix)])
        else:
            base = candidate
        base = base.resolve()
        if base.parent != map_dir:
            QMessageBox.warning(self, "Đường dẫn không hợp lệ", "Chỉ được xóa bản đồ trong ~/maps.")
            return

        files = [Path(f"{base}{suffix}") for suffix in (".yaml", ".pgm", ".posegraph", ".data")]
        existing = [path for path in files if path.is_file()]
        if not existing:
            self.refresh_saved_maps()
            QMessageBox.information(self, "Không tìm thấy tệp", "Các tệp của bản đồ này đã bị xóa.")
            return
        file_list = "\n".join(f"• {path.name}" for path in existing)
        answer = QMessageBox.question(
            self,
            "Xác nhận xóa bản đồ",
            f"Xóa bản đồ '{base.name}' và các tệp liên quan sau?\n\n{file_list}\n\n"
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
        self.statusBar().showMessage(f"Đã xóa bản đồ {base.name} và các tệp liên quan.", 6000)

    def _sync_map_selection(self, index: int) -> None:
        source = self.sender()
        target = self.nav_map_combo if source is self.amcl_map_combo else self.amcl_map_combo
        target.blockSignals(True)
        target.setCurrentIndex(target.findData(source.itemData(index)))
        target.blockSignals(False)
        self.load_overview_map(source.itemData(index))
        self.load_overview_destinations(source.itemData(index))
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

    def on_route_graph_saved(self, graph_path: str) -> None:
        """Refresh the app canvas and transient-local RViz route overlay."""
        try:
            self.route_map_view.load_graph(graph_path)
            self.ros.publish_route_graph(self.route_map_view.nodes, self.route_map_view.edges)
            self.statusBar().showMessage(f"Đã đồng bộ route vào app và RViz: {Path(graph_path).name}", 7000)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.statusBar().showMessage(f"Không đồng bộ được route graph: {exc}", 7000)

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
            self.statusBar().showMessage(
                f"Đã lưu '{label}'. Dùng nhãn Station A, Station B hoặc Station C "
                "để nhận diện trạm trong sơ đồ LabVIEW.", 7000
            )
        except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
            QMessageBox.warning(self, "Không lưu được điểm đến", str(exc))

    def send_overview_destination(self) -> None:
        label = self.overview_destination_name.text().strip() or "điểm đã chọn"
        self.goal_x.setValue(self.overview_goal_x.value())
        self.goal_y.setValue(self.overview_goal_y.value())
        self.goal_theta.setValue(self.overview_goal_theta.value())
        if not self._launch_alive("navigation"):
            QMessageBox.warning(self, "Nav2 chưa chạy", "Bật AMCL, đặt pose map và bật Nav2 trước khi gửi điểm đến.")
            return
        self.send_goal()
        self.statusBar().showMessage(
            f"Đã gửi goal '{label}' tại ({self.overview_goal_x.value():.2f}, {self.overview_goal_y.value():.2f}).",
            7000,
        )

    def start_delivery_loop(self) -> None:
        map_path = self.nav_map_combo.currentData() if hasattr(self, "nav_map_combo") else None
        if not map_path:
            QMessageBox.warning(self, "Chưa chọn bản đồ", "Chọn bản đồ chuẩn hóa trước khi chạy tuyến lặp.")
            return
        if not self._launch_alive("navigation"):
            QMessageBox.warning(self, "Nav2 chưa chạy", "Bật định vị AMCL và Nav2 trước khi chạy tuyến giao hàng.")
            return
        if not self.nav2_action_ready or not self._has_fresh_nav_scan():
            QMessageBox.warning(
                self,
                "Nav2 chưa sẵn sàng",
                "Chưa gửi tuyến lặp để tránh Nav2 lập kế hoạch khi action server hoặc LiDAR/TF chưa sẵn sàng.\n\n"
                + self._nav_scan_diagnostic(),
            )
            return
        try:
            raw_points = json.loads(self._destination_file(map_path).read_text(encoding="utf-8"))
            points = [(float(p["x"]), float(p["y"]), float(p.get("theta", 0.0))) for p in raw_points]
            labels = [str(p.get("label", "")).strip() or f"Goal {i + 1}" for i, p in enumerate(raw_points)]
        except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            QMessageBox.warning(self, "Không đọc được điểm giao hàng", str(exc))
            return
        if not points:
            QMessageBox.warning(self, "Chưa có điểm giao hàng", "Lưu ít nhất một điểm đến trên bản đồ chuẩn hóa.")
            return
        # Saved points often use theta=0 as a placeholder. Give each point
        # the heading of its outgoing leg. The previous/next chord does not
        # describe the leg order at a corner and can point across a nearby
        # crossing instead of toward the next delivery point.
        if len(points) > 1:
            oriented_points = []
            count = len(points)
            for index, (x, y, _theta) in enumerate(points):
                following = points[(index + 1) % count]
                dx = following[0] - x
                dy = following[1] - y
                if math.hypot(dx, dy) < 1e-6:
                    theta = points[index][2]
                else:
                    theta = math.atan2(dy, dx)
                oriented_points.append((x, y, theta))
            points = oriented_points
        self.delivery_loop_points = points
        self.delivery_loop_labels = labels
        self.delivery_loop_total = self.delivery_loop_count.value()
        self.delivery_loop_round = 0
        self.delivery_loop_retry_count = 0
        self.delivery_loop_waypoint_index = 0
        self.delivery_loop_active = True
        self.start_delivery_loop_button.setEnabled(False)
        self.stop_delivery_loop_button.setEnabled(True)
        self.set_mode("NAV")
        self._send_delivery_loop_round()

    def _send_delivery_loop_round(self) -> None:
        if not self.delivery_loop_active or not self.delivery_loop_points:
            return
        # Send the remaining stations as one NavigateThroughPoses action. This
        # avoids stopping and restarting the planner/controller at every
        # station. Nav2 feedback still confirms intermediate arrivals, which
        # are forwarded to the LabVIEW station indicator.
        start_index = self.delivery_loop_waypoint_index
        if not 0 <= start_index < len(self.delivery_loop_points):
            self.stop_delivery_loop()
            return
        route_points = self.delivery_loop_points[start_index:]
        route_labels = self.delivery_loop_labels[start_index:]
        self.delivery_loop_batch_start_index = start_index
        self.delivery_loop_batch_size = len(route_points)
        if len(route_points) >= 2:
            accepted = self.ros.navigate_through_poses(
                route_points, frame_id="map", labels=route_labels
            )
        else:
            # NavigateThroughPoses requires at least two poses. This case is
            # used when retrying only the final station after a partial route.
            x, y, theta = route_points[0]
            accepted = self.ros.navigate_to(x, y, theta, label=route_labels[0])
        if not accepted:
            self.stop_delivery_loop()
            return
        next_round = self.delivery_loop_round + 1
        total_text = "∞" if self.delivery_loop_total == 0 else str(self.delivery_loop_total)
        self.statusBar().showMessage(
            f"Tuyến giao hàng: vòng {next_round}/{total_text}, "
            f"đang chạy từ điểm {start_index + 1}/{len(self.delivery_loop_points)} "
            f"qua {len(route_points)} điểm."
        )

    def stop_delivery_loop(self) -> None:
        was_active = self.delivery_loop_active
        self.delivery_loop_active = False
        self.delivery_loop_points = []
        self.delivery_loop_waypoint_index = 0
        self.delivery_loop_batch_start_index = 0
        self.delivery_loop_batch_size = 0
        if hasattr(self, "start_delivery_loop_button"):
            self.start_delivery_loop_button.setEnabled(True)
            self.stop_delivery_loop_button.setEnabled(False)
        if was_active:
            self.ros.cancel_navigation()
            self.statusBar().showMessage("Đã dừng tuyến giao hàng lặp.", 5000)

    def _start_launch(self, role: str, launch_file: str, extra=None) -> subprocess.Popen:
        self._stop_launch(role)
        args = ["ros2", "launch", "mecanum_robot", launch_file]
        if extra:
            args.extend(extra)
        process = subprocess.Popen(args, start_new_session=True)
        self.nav_processes[role] = process
        return process

    def _start_process(self, role: str, args: List[str]) -> subprocess.Popen:
        """Start a dashboard-owned process group so it is reaped on app exit."""
        self._stop_launch(role)
        process = subprocess.Popen(args, start_new_session=True)
        self.nav_processes[role] = process
        return process

    def _stop_launch(self, role: str) -> None:
        process = self.nav_processes.pop(role, None)
        if process is None or process.poll() is not None:
            return
        for sig, timeout in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 1.0)):
            if process.poll() is not None:
                break
            try:
                os.killpg(os.getpgid(process.pid), sig)
            except (ProcessLookupError, PermissionError):
                break
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                continue

    def _launch_alive(self, role: str) -> bool:
        process = self.nav_processes.get(role)
        return process is not None and process.poll() is None

    def stop_all_navigation(self) -> None:
        """Kill every dashboard-owned launch tree (also runs on window close)."""
        for role in list(self.nav_processes):
            self._stop_launch(role)

    def _set_status_label(self, label: QLabel, text: str, background: str) -> None:
        label.setText(text)
        label.setStyleSheet(
            f"font-weight:600; padding:6px; background:{background}; border-radius:4px"
        )

    def build_navigation(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)

        left = QVBoxLayout()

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
        resume_hint.setStyleSheet("color:#777; font-size:10px")
        map_layout.addWidget(resume_hint)
        slam_row = QHBoxLayout()
        slam_start = QPushButton("Bắt đầu lập bản đồ (SLAM)")
        slam_start.setStyleSheet("font-weight:700; background:#2e7d32; color:white")
        slam_start.clicked.connect(self.start_slam)
        slam_stop = QPushButton("Dừng SLAM")
        slam_stop.clicked.connect(self.stop_slam)
        slam_row.addWidget(slam_start, 2)
        slam_row.addWidget(slam_stop, 1)
        map_layout.addLayout(slam_row)
        save_button = QPushButton("LƯU BẢN ĐỒ hiện tại")
        save_button.setStyleSheet("font-weight:700; background:#1565c0; color:white")
        save_button.clicked.connect(self.save_map)
        map_layout.addWidget(save_button)
        self.slam_status = QLabel("SLAM: đang tắt")
        self._set_status_label(self.slam_status, "SLAM: đang tắt", "#5d1f1f")
        map_layout.addWidget(self.slam_status)
        left.addWidget(map_box)

        loc_box = QGroupBox("2) ĐỊNH VỊ — AMCL trên bản đồ đã lưu")
        loc_layout = QVBoxLayout(loc_box)
        map_select_row = QHBoxLayout()
        map_select_row.addWidget(QLabel("Bản đồ đã lưu:"))
        self.amcl_map_combo = QComboBox()
        self.amcl_map_combo.currentIndexChanged.connect(self._sync_map_selection)
        map_select_row.addWidget(self.amcl_map_combo, 1)
        refresh_maps = QPushButton("Tải lại")
        refresh_maps.clicked.connect(self.refresh_saved_maps)
        map_select_row.addWidget(refresh_maps)
        delete_amcl_map = QPushButton("Xóa map")
        delete_amcl_map.clicked.connect(
            lambda: self.delete_selected_map(self.amcl_map_combo)
        )
        map_select_row.addWidget(delete_amcl_map)
        loc_layout.addLayout(map_select_row)
        loc_row = QHBoxLayout()
        amcl_start = QPushButton("Bật AMCL (nạp bản đồ)")
        amcl_start.setStyleSheet("font-weight:700; background:#6a1b9a; color:white")
        amcl_start.clicked.connect(self.start_amcl)
        amcl_stop = QPushButton("Tắt AMCL")
        amcl_stop.clicked.connect(self.stop_amcl)
        loc_row.addWidget(amcl_start, 2)
        loc_row.addWidget(amcl_stop, 1)
        loc_layout.addLayout(loc_row)
        loc_hint = QLabel(
            "RViz bản đồ chính dùng frame odom nên không dùng 2D Pose Estimate ở cửa sổ này "
            "để khởi tạo AMCL. Hãy nhập x, y, θ theo bản đồ rồi bấm 'Đặt vị trí đầu (AMCL)', "
            "hoặc dùng 2D Pose Estimate trong cửa sổ RViz Nav2 (frame map)."
        )
        loc_hint.setWordWrap(True)
        loc_hint.setStyleSheet("color:#bdbdbd; font-size:11px")
        loc_layout.addWidget(loc_hint)
        self.amcl_status = QLabel("AMCL: đang tắt")
        self._set_status_label(self.amcl_status, "AMCL: đang tắt", "#5d1f1f")
        loc_layout.addWidget(self.amcl_status)
        left.addWidget(loc_box)

        nav_box = QGroupBox("3) NAV2 — tìm đường & tự hành tới đích")
        nav_layout = QVBoxLayout(nav_box)
        nav_map_row = QHBoxLayout()
        nav_map_row.addWidget(QLabel("Bản đồ điều hướng:"))
        self.nav_map_combo = QComboBox()
        self.nav_map_combo.currentIndexChanged.connect(self._sync_map_selection)
        nav_map_row.addWidget(self.nav_map_combo, 1)
        delete_nav_map = QPushButton("Xóa map")
        delete_nav_map.clicked.connect(
            lambda: self.delete_selected_map(self.nav_map_combo)
        )
        nav_map_row.addWidget(delete_nav_map)
        nav_layout.addLayout(nav_map_row)
        nav_row = QHBoxLayout()
        nav_start = QPushButton("Bật Nav2")
        nav_start.setStyleSheet("font-weight:700; background:#ef6c00; color:white")
        nav_start.clicked.connect(self.start_nav2)
        nav_stop = QPushButton("Tắt Nav2")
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
        speed_row = QHBoxLayout()
        speed_row.addWidget(QLabel("Tốc độ chung"))
        self.nav_speed_slider = QSlider(Qt.Horizontal)
        self.nav_speed_slider.setRange(30, 100)
        self.nav_speed_slider.setValue(100)
        self.nav_speed_slider.setTickInterval(10)
        self.nav_speed_slider.setTickPosition(QSlider.TicksBelow)
        self.nav_speed_value = QLabel("100%")
        self.nav_speed_value.setMinimumWidth(48)
        self.nav_speed_slider.setToolTip(
            "Nhân đồng đều các giới hạn tịnh tiến, đi ngang và quay bên dưới."
        )
        self.nav_speed_slider.valueChanged.connect(self.on_nav_speed_changed)
        speed_row.addWidget(self.nav_speed_slider, 1)
        speed_row.addWidget(self.nav_speed_value)
        nav_layout.addLayout(speed_row)
        pwm_row = QHBoxLayout()
        pwm_row.addWidget(QLabel("PWM tối đa Nav2"))
        self.nav_pwm_slider = QSlider(Qt.Horizontal)
        # This is a Nav2 output ceiling; 255 allows matching full manual PWM.
        # Manual/auto controls remain independent.
        self.nav_pwm_slider.setRange(NAV_PWM_OPERATIONAL_MIN, 255)
        self.nav_pwm_slider.setValue(200)
        self.nav_pwm_slider.setTickInterval(10)
        self.nav_pwm_slider.setTickPosition(QSlider.TicksBelow)
        self.nav_pwm_value = QLabel("200/255")
        self.nav_pwm_value.setMinimumWidth(58)
        self.nav_pwm_slider.setToolTip(
            "Đây là PWM tối đa của Nav2, đồng thời tỷ lệ hóa vận tốc tối đa theo "
            "dải tốc độ vật lý của bánh (60 RPM ≈ 0,25 m/s). Firmware hiện tại "
            "xác nhận tối đa PWM 200; vì vậy chọn 200 trở lên dùng toàn bộ dải tốc độ. "
            "Bánh đang chạy có "
            "sàn khởi động 120 PWM; PID cân tốc độ từng bánh và STM32 chặn đầu ra "
            "không vượt mức đã chọn (hoặc mức firmware xác nhận). Tốc độ tức thời "
            "vẫn theo đường đi và giới hạn "
            "an toàn của costmap. Chỉ áp dụng cho Nav2."
        )
        self.nav_pwm_slider.valueChanged.connect(self.on_nav_pwm_changed)
        pwm_row.addWidget(self.nav_pwm_slider, 1)
        pwm_row.addWidget(self.nav_pwm_value)
        nav_layout.addLayout(pwm_row)
        limits_grid = QGridLayout()
        self.nav_speed_xy = self.make_float(0.01, 0.25, 0.25, 2, " m/s")
        self.nav_speed_lateral = self.make_float(0.01, 0.18, 0.18, 2, " m/s")
        self.nav_speed_rotation = self.make_float(0.05, 1.10, 1.10, 2, " rad/s")
        for title, field in (
            ("Tịnh tiến XY", self.nav_speed_xy),
            ("Đi ngang", self.nav_speed_lateral),
            ("Quay tại chỗ", self.nav_speed_rotation),
        ):
            label = QLabel(title)
            label.setToolTip(
                "Giới hạn độ lớn vận tốc tiến/ngang tổng hợp; khi đi chéo, "
                "hai thành phần cùng nằm trong giới hạn này."
                if field is self.nav_speed_xy
                else "Giới hạn riêng của vận tốc ngang."
                if field is self.nav_speed_lateral
                else "Giới hạn tốc độ quay quanh trục đứng."
            )
            column = (self.nav_speed_xy, self.nav_speed_lateral, self.nav_speed_rotation).index(field)
            limits_grid.addWidget(label, 0, column)
            limits_grid.addWidget(field, 1, column)
            field.valueChanged.connect(self.on_nav_motion_limits_changed)
        nav_layout.addLayout(limits_grid)
        self.nav_speed_effective = QLabel()
        self.nav_speed_effective.setStyleSheet("font-weight:600; color:#245b78")
        nav_layout.addWidget(self.nav_speed_effective)
        self.update_nav_speed_summary()
        speed_hint = QLabel(
            "Các ô giới hạn chỉnh được trực tiếp và có hiệu lực ngay. Đây là vận tốc "
            "robot (m/s, rad/s), không phải PWM. Muốn giữ thông số sau khi mở lại "
            "ứng dụng, bấm Lưu ở tab SLAM & Nav2."
        )
        speed_hint.setWordWrap(True)
        speed_hint.setStyleSheet("color:#bdbdbd; font-size:11px")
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
        send_goal.setStyleSheet("font-weight:700; background:#00838f; color:white")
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
        open_route_tool = QPushButton("Mở Nav2 Route Tool (chuẩn hóa map / chỉnh tuyến)")
        open_route_tool.setToolTip(
            "Chuẩn hóa biên occupancy thành map độ phân giải mịn hơn, hoặc chỉnh route graph. "
            "Map gốc được giữ lại để phục hồi."
        )
        open_route_tool.clicked.connect(self.open_nav2_route_tool)
        nav_layout.addWidget(open_route_tool)
        self.nav_status = QLabel("Nav2: đang tắt")
        self._set_status_label(self.nav_status, "Nav2: đang tắt", "#5d1f1f")
        nav_layout.addWidget(self.nav_status)
        self.refresh_saved_maps()
        self.ros.set_nav_speed_scale(self.nav_speed_slider.value())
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
        self.wsl_udp_button.setStyleSheet("font-weight:700; background:#1565c0; color:white")
        self.wsl_udp_button.clicked.connect(self.start_windows_gamepad_udp)
        self.wsl_udp_button.setToolTip(
            "Dùng khi tay cầm kết nối với Windows (Bluetooth hoặc cáp USB/Type-C). "
            "Windows (joy_win_sender.py) gửi UDP -> cầu UDP trong WSL2 -> /joy."
        )
        gamepad_layout.addWidget(self.wsl_udp_button)

        self.usb_joy_button = QPushButton("Tay cầm USB/Type-C → joy_node trực tiếp")
        self.usb_joy_button.setStyleSheet("font-weight:700; background:#2e7d32; color:white")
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
        gamepad_hint.setStyleSheet("color:#bdbdbd; font-size:11px")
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
            "3. Tắt SLAM, bật AMCL (nạp bản đồ vừa lưu), đặt vị trí đầu.\n"
            "4. Bật Nav2, nhập toạ độ đích rồi bấm ĐI TỚI ĐÍCH."
        )
        steps.setWordWrap(True)
        flow_layout.addWidget(steps)
        left.addWidget(flow_box)
        left.addStretch()
        right.addStretch()

        layout.addLayout(left, 1)
        layout.addLayout(right, 1)
        return page

    def start_slam(self) -> None:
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
            answer = QMessageBox.question(
                self,
                "Tiếp tục bản đồ cũ?",
                f"SLAM sẽ nạp pose graph '{base.name}' và nối dữ liệu mới vào bản đồ cũ.\n\n"
                "Chỉ tiếp tục nếu đây là cùng môi trường và robot đang gần vị trí bắt đầu/dock "
                "của lần lập bản đồ trước, đồng thời map cũ không bị méo. Muốn tạo map mới, "
                "chọn '-- Bản đồ mới'.",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer != QMessageBox.Yes:
                return
            launch_args = [f"map_file_name:={base}", "map_start_at_dock:=true"]
        # SLAM and AMCL both publish map -> odom; they must never overlap.
        self.set_mode("STOP")
        self.stop_nav2()
        self.stop_amcl()
        self.map_pose_received = False
        self.latest_map_pose = None
        self.map_pose_last_received = 0.0
        self.ground_plot.set_pose_unavailable()
        self.ground_plot.clear_path()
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
        self.ros.set_rviz_frame_mode("map")
        self.slam_odometry_degraded = False
        if resume_base:
            label = Path(resume_base).name
            self._set_status_label(self.slam_status, f"SLAM: đang tiếp tục ({label})", "#1b5e20")
            self.statusBar().showMessage(
                f"Đang tiếp tục pose graph {label}; robot nên ở gần dock/vị trí bắt đầu cũ.", 7000
            )
        else:
            self._set_status_label(self.slam_status, "SLAM: đang chạy (lập bản đồ mới)", "#1b5e20")
            self.statusBar().showMessage("Đã bật SLAM Toolbox để lập bản đồ mới.", 5000)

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

    def stop_slam(self) -> None:
        if self.mode != "STOP" or self._launch_alive("navigation"):
            self.set_mode("STOP")
        self._stop_launch("slam")
        if not self._launch_alive("localization"):
            self.map_pose_received = False
            self.ground_plot.set_pose_unavailable()
        self._sync_rviz_frame_mode()
        self._set_status_label(self.slam_status, "SLAM: đang tắt", "#5d1f1f")
        self.statusBar().showMessage("Đã dừng SLAM.", 5000)

    def start_amcl(self) -> None:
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
        self.ground_plot.set_pose_unavailable()
        self.ground_plot.clear_path()
        self._start_launch("localization", "localization.launch.py", [f"map:={map_file}"])
        self.ros.set_rviz_frame_mode("map_static")
        self.localization_map = selected_map_path
        self._refresh_normalized_map_visibility()
        # AMCL's YAML initial pose is configured, but several Humble launches
        # in the field remained active without map->odom until an operator
        # sent /initialpose. Retry once after lifecycle bringup if no map pose
        # has arrived; this uses the same known staging pose as nav2_params.
        QTimer.singleShot(
            2500,
            lambda selected=str(map_file.resolve()): self._ensure_amcl_initial_pose(selected, 1),
        )
        self._set_status_label(self.amcl_status, f"AMCL: đang chạy ({map_file.name})", "#4a148c")
        self.statusBar().showMessage(
            "Đã bật AMCL với pose khởi đầu mặc định đã lưu. Nếu robot đặt chỗ khác, cập nhật bằng 'Đặt vị trí đầu (AMCL)' hoặc 2D Pose Estimate.",
            7000,
        )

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
        if not self._launch_alive("slam"):
            self.map_pose_received = False
            self.ground_plot.set_pose_unavailable()
        self._sync_rviz_frame_mode()
        self.localization_map = None
        self._refresh_normalized_map_visibility()
        self._set_status_label(self.amcl_status, "AMCL: đang tắt", "#5d1f1f")

    def start_nav2(self) -> None:
        if not (self._launch_alive("localization") or self._launch_alive("slam")):
            QMessageBox.warning(
                self, "Chưa định vị", "Hãy bật AMCL (hoặc SLAM) trước khi bật Nav2."
            )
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
        if self._launch_alive("localization"):
            selected_map = self.nav_map_combo.currentData()
            if not selected_map:
                QMessageBox.warning(self, "Chưa chọn bản đồ", "Chọn bản đồ đã lưu trước khi bật Nav2.")
                return
            if getattr(self, "localization_map", None) != str(Path(selected_map).resolve()):
                QMessageBox.warning(
                    self, "Bản đồ chưa được nạp",
                    "Bản đồ đã chọn khác bản đồ AMCL đang chạy. Tắt AMCL rồi bật lại với bản đồ đã chọn.",
                )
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
        self.nav2_action_ready = False
        self._refresh_normalized_map_visibility()
        self.set_mode("NAV")
        self._set_status_label(self.nav_status, "Nav2: đang chạy", "#e65100")
        self.statusBar().showMessage("Đã bật Nav2 — robot ở chế độ ĐIỀU HƯỚNG.", 6000)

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
        if getattr(self, "delivery_loop_active", False):
            self.stop_delivery_loop()
        if self.mode == "NAV":
            self.set_mode("STOP")
        else:
            self._stop_nav2_process()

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
            "Chưa nhận xác nhận costmap. Kiểm tra robot_controller và topic "
            "/robot/rviz_costmap_visibility/status."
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

    def send_initial_pose(self) -> None:
        self.ros.send_initial_pose(
            self.goal_x.value(), self.goal_y.value(), self.goal_theta.value()
        )
        self.statusBar().showMessage("Đã gửi vị trí đầu cho AMCL.", 5000)

    def open_nav2_rviz(self) -> None:
        self.statusBar().showMessage(
            "RViz mapping đang mở đã có Navigation 2 panel, Nav2 Goal, costmap và quỹ đạo.",
            6000,
        )

    def open_nav2_route_tool(self) -> None:
        """Open the map contour normalizer and continuous-drawing route designer."""
        selected_map = self.nav_map_combo.currentData()
        if not selected_map:
            QMessageBox.warning(
                self,
                "Chưa chọn bản đồ",
                "Route Tool cần file occupancy map YAML. Hãy lưu map SLAM, tải lại danh sách "
                "và chọn đúng map đang dùng cho AMCL/Nav2.",
            )
            return

        try:
            dialog = RouteGraphDialog(str(selected_map), self)
            dialog.map_saved.connect(self.on_route_map_saved)
            dialog.graph_saved.connect(self.on_route_graph_saved)
            dialog.map_selected.connect(self.on_route_map_selected)
            self.route_tool_dialog = dialog
            dialog.show()
            dialog.raise_()
            dialog.activateWindow()
            self.statusBar().showMessage("Đã mở Route Designer căn theo tọa độ map.", 7000)
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
            QMessageBox.warning(self, "Không mở được Route Tool", f"Không tải được map đã chọn: {exc}")

    def on_route_map_selected(self, map_yaml: str) -> None:
        path = Path(map_yaml).resolve()
        self.refresh_saved_maps(path)
        if self._launch_alive("localization") or self._launch_alive("navigation"):
            self.statusBar().showMessage(
                f"Route Tool đang sửa {path.stem}. Map đã chọn cho lần bật kế tiếp; "
                "stack AMCL/Nav2 đang chạy chưa đổi map.", 10000
            )

    def on_route_map_saved(self, map_yaml: str) -> None:
        """Refresh the app map and reload AMCL/Nav2 so all map consumers agree."""
        map_path = Path(map_yaml).resolve()
        self.refresh_saved_maps(map_path)
        self.load_overview_map(str(map_path))
        if self._launch_alive("slam"):
            self.statusBar().showMessage(
                "Đã lưu map và cập nhật preview. SLAM đang phát map trực tiếp; map chỉnh sửa sẽ được dùng khi bật AMCL sau khi dừng SLAM.",
                10000,
            )
            return

        amcl_was_running = self._launch_alive("localization")
        nav_was_running = self._launch_alive("navigation")
        if not (amcl_was_running or nav_was_running):
            self.statusBar().showMessage("Đã lưu map; AMCL/Nav2 sẽ dùng ảnh mới ở lần bật kế tiếp.", 7000)
            return

        # Reloading a static map requires restarting its map_server. Stop the
        # controller stack first so no goal continues while localization resets.
        self.ros.cancel_navigation()
        self.set_mode("STOP")
        self.stop_nav2()
        self.stop_amcl()
        self._pending_map_nav_restart = nav_was_running
        self.statusBar().showMessage("Đã dừng điều hướng an toàn; đang nạp lại map đã chỉnh…", 10000)
        QTimer.singleShot(800, self._restart_saved_map_localization)

    def _restart_saved_map_localization(self) -> None:
        selected = self.amcl_map_combo.currentData()
        if not selected or not Path(selected).is_file():
            self.statusBar().showMessage("Map đã lưu, nhưng không tìm thấy lựa chọn AMCL để nạp lại.", 10000)
            return
        self.start_amcl()
        if getattr(self, "_pending_map_nav_restart", False):
            self._wait_for_map_tf_before_nav(0)

    def _wait_for_map_tf_before_nav(self, attempt: int) -> None:
        if self.map_pose_received:
            self.start_nav2()
            self.statusBar().showMessage("Đã nạp map mới và khởi động lại AMCL/Nav2.", 8000)
            self._pending_map_nav_restart = False
            return
        if attempt >= 40:
            self.statusBar().showMessage(
                "Map mới đã nạp vào AMCL nhưng chưa có TF map→odom; đặt initial pose rồi bật Nav2 lại.",
                12000,
            )
            self._pending_map_nav_restart = False
            return
        QTimer.singleShot(500, lambda: self._wait_for_map_tf_before_nav(attempt + 1))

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
        if status in ("sending", "route_sending"):
            self._set_status_label(self.nav_status, "Nav2: đang gửi đích…", "#e65100")
        elif status in ("accepted", "route_accepted"):
            self._set_status_label(self.nav_status, "Nav2: đã nhận đích, đang di chuyển", "#e65100")
        elif status == "feedback":
            self._set_status_label(
                self.nav_status,
                "Nav2: đang tới đích  x={:.2f} y={:.2f}".format(
                    float(data.get("x", 0.0)), float(data.get("y", 0.0))
                ),
                "#e65100",
            )
        elif status == "route_feedback":
            remaining = data.get("remaining")
            if self.delivery_loop_active and remaining is not None:
                completed_in_batch = max(
                    0, min(self.delivery_loop_batch_size,
                           self.delivery_loop_batch_size - int(remaining))
                )
                self.delivery_loop_waypoint_index = min(
                    len(self.delivery_loop_points) - 1,
                    self.delivery_loop_batch_start_index + completed_in_batch,
                )
            suffix = f", còn {remaining} goal" if remaining is not None else ""
            self._set_status_label(
                self.nav_status, f"Nav2: đang chạy tuyến{suffix}", "#e65100"
            )
        elif status == "finished":
            self._set_status_label(self.nav_status, "Nav2: đã tới đích", "#1b5e20")
            if self.delivery_loop_active:
                self._delivery_loop_result(int(data.get("result", -1)))
        elif status == "route_finished":
            if self.delivery_loop_active:
                self._delivery_loop_result(int(data.get("result", -1)))
            elif int(data.get("result", -1)) == 4:
                self._set_status_label(self.nav_status, "Nav2: đã hoàn thành tuyến", "#1b5e20")
            else:
                self._set_status_label(self.nav_status, "Nav2: tuyến không hoàn thành", "#8b0000")
        elif status in ("cancelled", "rejected"):
            if self.delivery_loop_active:
                self.stop_delivery_loop()
            self._set_status_label(self.nav_status, "Nav2: đã huỷ đích", "#5d1f1f")
        elif status == "error":
            if self.delivery_loop_active:
                self.stop_delivery_loop()
            self._set_status_label(self.nav_status, f"Nav2 lỗi: {data.get('detail', '')}", "#8b0000")

    def _delivery_loop_result(self, result: int) -> None:
        if result != 4:
            # Retry from the last waypoint reported by NavigateThroughPoses
            # feedback, preserving already confirmed LabVIEW stations.
            if self.delivery_loop_retry_count < 2:
                self.delivery_loop_retry_count += 1
                point_index = self.delivery_loop_waypoint_index
                label = (self.delivery_loop_labels[point_index]
                         if point_index < len(self.delivery_loop_labels) else "điểm hiện tại")
                self._set_status_label(
                    self.nav_status,
                    f"Nav2 chưa hoàn tất từ {label}; đang thử lại các điểm còn lại "
                    f"({self.delivery_loop_retry_count}/2)…",
                    "#e65100",
                )
                QTimer.singleShot(1500, self._send_delivery_loop_round)
                return
            point_index = self.delivery_loop_waypoint_index
            label = (self.delivery_loop_labels[point_index]
                     if point_index < len(self.delivery_loop_labels) else "không xác định")
            self.stop_delivery_loop()
            self._set_status_label(
                self.nav_status,
                f"Tuyến dừng an toàn tại {label}: Nav2 thất bại sau 3 lần thử tuyến còn lại.",
                "#8b0000",
            )
            return
        self.delivery_loop_retry_count = 0
        self.delivery_loop_waypoint_index = 0
        self.delivery_loop_round += 1
        if self.delivery_loop_total and self.delivery_loop_round >= self.delivery_loop_total:
            self.delivery_loop_active = False
            self.start_delivery_loop_button.setEnabled(True)
            self.stop_delivery_loop_button.setEnabled(False)
            self._set_status_label(self.nav_status, f"Đã hoàn tất {self.delivery_loop_round} vòng giao hàng.", "#1b5e20")
            return
        QTimer.singleShot(300, self._send_delivery_loop_round)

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
                self.refresh_saved_maps(normalized_map, reset_resume_selection=True)
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError, cv2.error) as exc:
                self.refresh_saved_maps(Path(target + ".yaml"), reset_resume_selection=True)
                QMessageBox.warning(
                    self,
                    "Map SLAM đã lưu, chuẩn hóa chưa hoàn tất",
                    "Map gốc vẫn an toàn và đã được đưa vào danh sách. Route Tool có thể thử "
                    f"chuẩn hóa lại sau.\n\nChi tiết: {exc}",
                )
            if not self._launch_alive("slam"):
                message = (
                    f"Đã lưu map SLAM và chuẩn hóa biên: {normalized_map.name}"
                    if normalized_map else f"Đã lưu map SLAM gốc: {target}.yaml"
                )
                self.statusBar().showMessage(message, 9000)
                return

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
                    self.statusBar().showMessage(message, 9000)
                else:
                    QMessageBox.warning(
                        self,
                        "Đã lưu map, chưa lưu pose graph",
                        "Occupancy map YAML/PGM đã lưu. SLAM không trả về pose graph; "
                        "hãy kiểm tra dịch vụ /slam_toolbox/serialize_map. " + details,
                    )

            serialize_process.finished.connect(serialized)
            serialize_process.start("ros2", [
                "service", "call", "/slam_toolbox/serialize_map",
                "slam_toolbox/srv/SerializePoseGraph", request,
            ])

        save_process.finished.connect(map_saved)
        save_process.start("ros2", ["run", "nav2_map_server", "map_saver_cli", "-f", target])
        if save_process.state() == QProcess.NotRunning:
            QMessageBox.warning(self, "Không chạy được", "Chưa cài nav2_map_server hoặc ROS chưa được source.")
            self._map_save_process = None
            return
        self.statusBar().showMessage(f"Đang lưu occupancy map vào {target}…", 7000)

    def closeEvent(self, event) -> None:
        if hasattr(self, "fusion_worker") and self.fusion_worker.isRunning():
            self.fusion_worker.requestInterruption()
            self.fusion_worker.wait(2500)
        if self.camera_stream is not None:
            self.camera_stream.requestInterruption()
            self.camera_stream.wait(3500)
        self.ros.send_gamepad(False)
        self.ros.send_command("both", "STOP")
        self.ros.send_twist(0.0, 0.0, 0.0)
        self.stop_all_navigation()
        event.accept()

    # ========================================================================
    # SLAM / Nav2 config save/load
    # ========================================================================
    def _slam_nav2_config_path(self) -> Path:
        # dashboard.py lives in <package>/mecanum_robot/.  The package's
        # source config directory is therefore one parent up, not two.
        return Path(__file__).resolve().parents[1] / "config" / "robot.yaml"

    def save_slam_nav2_config(self) -> None:
        """Persist SLAM values and write the active Nav2 costmap parameters."""
        path = self._slam_nav2_config_path()
        try:
            with open(path, "r", encoding="utf-8") as f:
                doc = yaml.safe_load(f) or {}
        except FileNotFoundError:
            doc = {}

        # Keep the runtime controller limits in the parameter block actually
        # loaded by state_estimation.launch.py.
        doc.setdefault("slam_toolbox", {}).setdefault("ros__parameters", {})
        doc.setdefault("robot_controller", {}).setdefault("ros__parameters", {})

        slam = doc["slam_toolbox"]["ros__parameters"]
        controller = doc["robot_controller"]["ros__parameters"]

        slam["resolution"] = float(self.slam_fields["resolution"].value())
        slam["max_laser_distance"] = float(self.slam_fields["max_laser_distance"].value())
        slam["minimum_travel_distance"] = float(self.slam_fields["minimum_travel_distance"].value())
        slam["transform_tolerance"] = float(self.slam_fields["transform_tolerance"].value())

        controller["nav_max_xy_speed_mps"] = float(self.nav_speed_xy.value())
        controller["nav_max_lateral_speed_mps"] = float(self.nav_speed_lateral.value())
        controller["nav_max_rotation_radps"] = float(self.nav_speed_rotation.value())
        controller["nav_speed_scale"] = self.nav_speed_slider.value() / 100.0
        controller["nav_pwm_limit"] = self.nav_pwm_slider.value()
        doc["mecanum_recovery"] = {
            key: (int(field.value()) if isinstance(field, QSpinBox) else float(field.value()))
            for key, field in self.recovery_fields.items()
        }

        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(doc, f, sort_keys=False, allow_unicode=True)

        params_path = Path(get_package_share_directory("mecanum_robot")) / "config" / "nav2_params.yaml"
        try:
            params = yaml.safe_load(params_path.read_text(encoding="utf-8")) or {}
            # Never shrink inflation below the measured inscribed radius of
            # the robot footprint; narrow the soft band with cost scaling.
            footprint_margin = float(self.nav_fields["footprint_margin"].value())
            footprint_inscribed_radius = max(0.16, 0.13 + footprint_margin)
            inflation = max(
                footprint_inscribed_radius,
                float(self.nav_fields["inflation_radius"].value()),
            )
            cost_scaling = float(self.nav_fields["cost_scaling_factor"].value())
            obstacle_range = float(self.nav_fields["obstacle_max_range"].value())
            raytrace_range = float(self.nav_fields["raytrace_max_range"].value())
            local_hz = float(self.nav_fields["local_update_frequency"].value())
            global_hz = float(self.nav_fields["global_update_frequency"].value())
            smoother = params["smoother_server"]["ros__parameters"]["simple_smoother"]
            smoother["tolerance"] = float(self.smoother_fields["tolerance"].value())
            smoother["max_its"] = int(self.smoother_iterations.value())
            smoother["do_refinement"] = self.smoother_refinement.isChecked()
            behavior = params["behavior_server"]["ros__parameters"]
            for key, field in self.behavior_fields.items():
                behavior[key] = float(field.value())
            if behavior["min_rotational_vel"] > behavior["max_rotational_vel"]:
                behavior["min_rotational_vel"] = behavior["max_rotational_vel"]
                self.behavior_fields["min_rotational_vel"].setValue(
                    behavior["max_rotational_vel"]
                )
            for costmap_name, frequency in (("local_costmap", local_hz), ("global_costmap", global_hz)):
                costmap = params[costmap_name][costmap_name]["ros__parameters"]
                costmap["update_frequency"] = frequency
                costmap["inflation_layer"]["inflation_radius"] = inflation
                costmap["inflation_layer"]["cost_scaling_factor"] = cost_scaling
                # Chassis CAD: 0.36 x 0.26 m. Expand its rectangular
                # collision footprint equally on all sides.
                half_x = 0.18 + footprint_margin
                half_y = 0.13 + footprint_margin
                costmap["footprint"] = (
                    f"[[{half_x:.3f}, {half_y:.3f}], [{half_x:.3f}, {-half_y:.3f}], "
                    f"[{-half_x:.3f}, {-half_y:.3f}], [{-half_x:.3f}, {half_y:.3f}]]"
                )
                # Apply the same LiDAR range to both live obstacle layers.
                if "obstacle_layer" in costmap:
                    scan = costmap["obstacle_layer"]["scan"]
                    scan["obstacle_max_range"] = obstacle_range
                    scan["raytrace_max_range"] = max(raytrace_range, obstacle_range)
            # MPPI must score the same inflation field that the local and
            # global costmaps publish; otherwise the UI can save a route
            # preference that disagrees with the live obstacle layers.
            mppi_obstacles = params["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]
            mppi_obstacles["inflation_radius"] = inflation
            mppi_obstacles["cost_scaling_factor"] = cost_scaling
            temp_path = params_path.with_suffix(".yaml.tmp")
            temp_path.write_text(yaml.safe_dump(params, sort_keys=False, allow_unicode=True), encoding="utf-8")
            temp_path.replace(params_path)
        except (OSError, KeyError, TypeError, ValueError) as exc:
            self.statusBar().showMessage(f"Đã lưu SLAM nhưng không ghi được costmap Nav2: {exc}", 8000)
            return

        self.statusBar().showMessage(
            f"Đã lưu SLAM, costmap, Smoother và Behaviors vào {path.name} và {params_path}. "
            "Khởi động lại Nav2 để áp dụng.", 8000
        )

    def load_slam_nav2_config(self) -> None:
        """Load SLAM settings and the costmap values used by Nav2."""
        path = self._slam_nav2_config_path()
        try:
            with open(path, "r", encoding="utf-8") as f:
                doc = yaml.safe_load(f) or {}
        except FileNotFoundError:
            self.statusBar().showMessage("Không tìm thấy config/robot.yaml", 3000)
            return

        slam = doc.get("slam_toolbox", {}).get("ros__parameters", {})

        for key in ("lidar_yaw_offset_deg", "resolution", "max_laser_distance", "minimum_travel_distance", "transform_tolerance"):
            if key in slam and key in self.slam_fields:
                self.slam_fields[key].setValue(float(slam[key]))

        try:
            params_path = Path(get_package_share_directory("mecanum_robot")) / "config" / "nav2_params.yaml"
            params = yaml.safe_load(params_path.read_text(encoding="utf-8")) or {}
            local = params["local_costmap"]["local_costmap"]["ros__parameters"]
            global_map = params["global_costmap"]["global_costmap"]["ros__parameters"]
            values = {
                "inflation_radius": max(
                    0.16,
                    local["inflation_layer"]["inflation_radius"],
                    global_map["inflation_layer"]["inflation_radius"],
                ),
                "cost_scaling_factor": local["inflation_layer"]["cost_scaling_factor"],
                "obstacle_max_range": local["obstacle_layer"]["scan"]["obstacle_max_range"],
                "raytrace_max_range": local["obstacle_layer"]["scan"]["raytrace_max_range"],
                "footprint_margin": max(
                    0.0,
                    min(
                        0.10,
                        min(
                            abs(float(point[0])) for point in yaml.safe_load(local["footprint"])
                        ) - 0.18,
                    ),
                ),
                "local_update_frequency": local["update_frequency"],
                "global_update_frequency": global_map["update_frequency"],
            }
            for key, value in values.items():
                self.nav_fields[key].setValue(float(value))
            smoother = params["smoother_server"]["ros__parameters"]["simple_smoother"]
            self.smoother_fields["tolerance"].setValue(float(smoother.get("tolerance", 0.0001)))
            self.smoother_iterations.setValue(int(smoother.get("max_its", 1000)))
            self.smoother_refinement.setChecked(bool(smoother.get("do_refinement", True)))
            behavior = params["behavior_server"]["ros__parameters"]
            for key, field in self.behavior_fields.items():
                field.setValue(float(behavior.get(key, field.value())))
            robot_config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            controller = robot_config.get("robot_controller", {}).get("ros__parameters", {})
            recovery = robot_config.get("mecanum_recovery", {})
            for key, field in self.recovery_fields.items():
                field.setValue(recovery.get(key, field.value()))
            speed_values = {
                "nav_max_xy_speed_mps": (self.nav_speed_xy, 0.25),
                "nav_max_lateral_speed_mps": (self.nav_speed_lateral, 0.18),
                "nav_max_rotation_radps": (self.nav_speed_rotation, 1.1),
            }
            for key, (field, default) in speed_values.items():
                field.setValue(float(controller.get(key, default)))
            scale = float(controller.get("nav_speed_scale", 1.0))
            self.nav_speed_slider.setValue(round(max(0.30, min(1.0, scale)) * 100))
            self.nav_pwm_slider.setValue(
                max(120, min(255, int(controller.get("nav_pwm_limit", 200))))
            )
            self.statusBar().showMessage(f"Đã nạp costmap Nav2 từ {params_path}", 3000)
        except (OSError, KeyError, TypeError, ValueError) as exc:
            self.statusBar().showMessage(f"Không đọc được tham số costmap Nav2: {exc}", 7000)
