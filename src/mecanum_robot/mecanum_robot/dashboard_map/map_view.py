"""Map canvas widget for the official NAV2 tool chỉnh bản đồ.
"""
from __future__ import annotations

from mecanum_robot.dashboard_map.common import *  # noqa: F401,F403

class RouteMapView(QWidget):
    """Map-coordinate canvas with occupancy map and Nav2 GeoJSON graph overlay."""

    destination_selected = pyqtSignal(float, float)
    route_stroke_finished = pyqtSignal(object)
    route_node_selected = pyqtSignal(int)
    cursor_moved = pyqtSignal(float, float)      # tọa độ map (m) dưới con trỏ — ADR-024
    measured = pyqtSignal(float, float)          # thước đo: chiều dài (m), góc (độ)
    map_edited = pyqtSignal()                    # ADR-050: một nét sửa map xong ⇒ làm mới xem trước costmap
    # ADR-031: công cụ như RViz trên bản đồ chuẩn hoá — (công cụ, x, y, yaw) sau khi nhấn-kéo-thả
    pose_tool_finished = pyqtSignal(str, float, float, float)
    virtual_shape_finished = pyqtSignal(object)   # dict: kind, points (world), radius_m, thickness_m
    POSE_TOOL_COLORS = {"initial": "#2e7d32", "goal2d": "#e91e63", "nav2": "#1565c0", "mark": "#ff8f00"}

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
        self.pose_tool = None            # None | "initial" | "goal2d" | "nav2" | "mark" (ADR-031)
        self._pose_drag = None           # (x0, y0, x1, y1) theo mét
        self.goal_yaw = None             # hướng của dấu đích đang chọn (vẽ mũi tên)
        self.selected_node_id = None
        self._route_stroke = []
        # ADR-024 — công cụ vẽ chính xác + xem trước làm sạch map
        self.preview_image = None        # QImage bản đã làm sạch (chưa áp dụng)
        self.show_preview = True         # False = so sánh: hiện bản gốc
        self.grid_spacing_m = 0.0        # 0 = tắt lưới
        self.wall_thickness_px = 2
        self.snap_angles = True
        self.snap_base_deg = 0.0         # hướng tường chính (độ, hệ ảnh)
        self.snap_endpoints_px = 0       # bắt điểm đầu tường vào tường gần trong bán kính (px); 0 = tắt
        self.measure_line = None         # (start_px, end_px) của lần đo gần nhất
        # Hình học ảo (vùng cấm / vùng chi phí) — toạ độ mét, vẽ đè, không ghi vào PGM.
        self.virtual_shapes = []
        self.selected_virtual_id = None
        self.virtual_draw_kind = None
        self.virtual_draw_cost = 254
        self.virtual_draw_thickness = 0.05
        self.setStyleSheet("background:#e8e4d8")

    def begin_virtual_draw(self, kind: str, cost: int = 254, thickness_m: float = 0.05) -> None:
        """Bật chế độ vẽ hình học ảo; không sửa một pixel occupancy nào."""
        kind = str(kind).lower()
        if kind not in ("polygon", "line", "circle", "rectangle"):
            raise ValueError(kind)
        self.edit_mode = True
        self.edit_tool = f"virtual_{kind}"
        self.virtual_draw_kind = kind
        self.virtual_draw_cost = int(cost)
        self.virtual_draw_thickness = float(thickness_m)
        self._polygon_points.clear()
        self._polygon_before = None
        self._stroke_start = None
        self._stroke_before = None
        self._preview_end = None
        self._mouse_down = False
        self.route_draw_enabled = False
        self.node_select_enabled = False
        self.setCursor(Qt.CrossCursor)
        self.update()

    def stop_virtual_draw(self) -> None:
        self.virtual_draw_kind = None
        self.edit_tool = "brush"
        self._polygon_points.clear()
        self._stroke_start = None
        self._preview_end = None
        self._mouse_down = False
        self.update()

    def _finish_virtual_polygon(self) -> None:
        points = [self.pixel_to_world(px, py) for px, py in self._polygon_points]
        self._polygon_points.clear()
        self._preview_end = None
        if len(points) >= 3:
            self.virtual_shape_finished.emit({
                "kind": "polygon", "points": points, "closed": True,
                "cost": self.virtual_draw_cost, "thickness_m": 0.0,
            })
        self.update()

    def load_map(self, yaml_path: str) -> None:
        with open(yaml_path, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
        if not isinstance(config, dict) or "image" not in config:
            raise ValueError(f"{Path(yaml_path).name} không phải occupancy map (thiếu khóa 'image') — hãy chọn file map, "
                             "không chọn file form hình học ảo *_virtual_forms.yaml")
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
        self.preview_image = None
        self.measure_line = None
        self.update()

    # ---- ADR-024: vẽ chính xác -------------------------------------------------------------------
    def _snapped_end(self, start, end):
        """Bắt góc đoạn start→end về bội 45° quanh hướng tường chính (giữ chiều dài)."""
        if not (self.snap_angles and start and end):
            return end
        dx, dy = snap_angle(end[0] - start[0], end[1] - start[1], self.snap_base_deg, 45.0)
        return (start[0] + dx, start[1] + dy)

    def _snap_point(self, pixel):
        """Bắt điểm vào ô tường (xám < 100) gần nhất trong ``snap_endpoints_px``; không có thì giữ nguyên."""
        radius = int(self.snap_endpoints_px)
        if radius <= 0 or pixel is None or self.map_image.isNull():
            return pixel
        cx, cy = int(round(pixel[0])), int(round(pixel[1]))
        best = None
        for y in range(max(0, cy - radius), min(self.map_image.height(), cy + radius + 1)):
            for x in range(max(0, cx - radius), min(self.map_image.width(), cx + radius + 1)):
                d2 = (x - cx) ** 2 + (y - cy) ** 2
                if d2 <= radius * radius and QColor(self.map_image.pixel(x, y)).red() < 100:
                    if best is None or d2 < best[0]:
                        best = (d2, (x + 0.5, y + 0.5))
        return best[1] if best else pixel

    def _draw_wall(self, start, end):
        if start is None or end is None:
            return
        painter = QPainter(self.map_image)
        color = QColor(self.paint_value, self.paint_value, self.paint_value)
        painter.setPen(QPen(color, max(1, int(self.wall_thickness_px)), Qt.SolidLine, Qt.SquareCap, Qt.MiterJoin))
        if self.selection_polygon:
            painter.setClipPath(self._selection_path())
        painter.drawLine(QPointF(*start), QPointF(*end))
        painter.end()
        self.update()

    def measure_length(self, start, end):
        """(m, độ) của đoạn đo trong hệ map (y lên)."""
        a, b = self.pixel_to_world(*start), self.pixel_to_world(*end)
        return math.hypot(b[0] - a[0], b[1] - a[1]), math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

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
            self.map_edited.emit()

    def redo_edit(self):
        if self._redo_stack:
            self._undo_stack.append(self.map_image.copy())
            self.map_image = self._redo_stack.pop()
            self.update()
            self.map_edited.emit()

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
                    if self.edit_tool == "virtual_polygon":
                        self._append_polygon_point(pixel)
                        self._preview_end = pixel
                        self.update()
                        return
                    if self.edit_tool in ("virtual_line", "virtual_circle", "virtual_rectangle"):
                        self._mouse_down = True
                        self._stroke_start = pixel
                        self._preview_end = pixel
                        self.update()
                        return
                    if self.edit_tool in ("selection", "outline", "filled_polygon"):
                        if self._polygon_before is None:
                            self._polygon_before = self.map_image.copy()
                        self._append_polygon_point(pixel)
                        self.update()
                        return
                    if self.edit_tool == "wall":
                        pixel = self._snap_point(pixel)
                    self._mouse_down = True
                    self._stroke_start = pixel
                    self._stroke_last = pixel
                    self._preview_end = pixel
                    self._stroke_before = self.map_image.copy()
                    if self.edit_tool in ("brush", "eraser", "eraser_free"):
                        self._draw_map_primitive(pixel, pixel, "brush")
                elif self.pose_tool:
                    wx, wy = self.pixel_to_world(*pixel)
                    self._pose_drag = (wx, wy, wx, wy)
                    self.update()
                    return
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
        if event.button() == Qt.LeftButton and self.edit_mode and self.edit_tool == "virtual_polygon":
            pixel = self.canvas_to_pixel(event.x(), event.y())
            if pixel is not None:
                self._append_polygon_point(pixel)
            self._finish_virtual_polygon()
            return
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
        hover = self.canvas_to_pixel(event.x(), event.y())
        if hover is not None:
            self.cursor_moved.emit(*self.pixel_to_world(*hover))
            if self.edit_mode and self.edit_tool in (
                    "virtual_line", "virtual_circle", "virtual_polygon", "virtual_rectangle"):
                self._preview_end = hover
                self.update()
            if self._pose_drag is not None:
                x0, y0, _x1, _y1 = self._pose_drag
                self._pose_drag = (x0, y0, *self.pixel_to_world(*hover))
                self.update()
                return
        if self._mouse_down:
            pixel = hover
            if pixel is not None and self.edit_mode and self.edit_tool in ("wall", "measure"):
                self._preview_end = self._snapped_end(self._stroke_start, pixel) if self.edit_tool == "wall" else pixel
                if self.edit_tool == "measure" and self._stroke_start:
                    self.measured.emit(*self.measure_length(self._stroke_start, pixel))
                self.update()
                return
            if pixel is not None:
                if self.route_draw_enabled and not self.edit_mode and not self.node_select_enabled:
                    world = self.pixel_to_world(*pixel)
                    if not self._route_stroke or math.dist(world, self._route_stroke[-1]) >= 0.025:
                        self._route_stroke.append(world)
                    self.update()
                    return
                self._preview_end = pixel
                if self.edit_tool in ("brush", "eraser", "eraser_free") and self._stroke_last:
                    self._draw_map_primitive(self._stroke_last, pixel, "brush")
                    self._stroke_last = pixel
                else:
                    self.update()
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton and hasattr(self, "_pan_anchor"):
            self._pan_anchor = None
            return
        if event.button() == Qt.LeftButton and self._pose_drag is not None:
            from mecanum_robot.nav_goal_math import drag_yaw
            x0, y0, x1, y1 = self._pose_drag
            self._pose_drag = None
            yaw = drag_yaw(x0, y0, x1, y1, default=self.robot_pose[2] if self.robot_pose else 0.0)
            if self.pose_tool != "initial":
                self.selected_goal, self.goal_yaw = (x0, y0), yaw
            self.pose_tool_finished.emit(self.pose_tool, x0, y0, yaw)
            self.update()
            return
        if (event.button() == Qt.LeftButton and self._mouse_down
                and self.edit_mode and self.edit_tool in (
                    "virtual_line", "virtual_circle", "virtual_rectangle")):
            end = self.canvas_to_pixel(event.x(), event.y()) or self._preview_end
            start = self._stroke_start
            self._mouse_down = False
            self._stroke_start = None
            self._preview_end = None
            if start and end:
                a = self.pixel_to_world(*start)
                b = self.pixel_to_world(*end)
                if self.edit_tool == "virtual_line":
                    if math.dist(a, b) > 1e-6:
                        self.virtual_shape_finished.emit({
                            "kind": "line", "points": [a, b], "closed": False,
                            "cost": self.virtual_draw_cost,
                            "thickness_m": self.virtual_draw_thickness,
                        })
                elif self.edit_tool == "virtual_rectangle":
                    x0, x1 = sorted((a[0], b[0]))
                    y0, y1 = sorted((a[1], b[1]))
                    if (x1 - x0) > 1e-6 and (y1 - y0) > 1e-6:
                        self.virtual_shape_finished.emit({
                            "kind": "rectangle",
                            "points": [(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
                            "closed": True,
                            "cost": self.virtual_draw_cost,
                        })
                else:
                    radius = math.dist(a, b)
                    if radius >= 0.02:
                        self.virtual_shape_finished.emit({
                            "kind": "circle", "points": [a], "closed": True,
                            "cost": self.virtual_draw_cost, "radius_m": radius,
                        })
            self.update()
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
            elif self.edit_tool == "wall":
                self.map_image = before.copy()
                end = self._snapped_end(self._stroke_start, end)
                if not self.snap_angles:
                    end = self._snap_point(end)
                self._draw_wall(self._stroke_start, end)
            elif self.edit_tool == "measure" and self._stroke_start and end:
                self.measure_line = (self._stroke_start, end)
                self.measured.emit(*self.measure_length(self._stroke_start, end))
            if before is not None and self.map_image != before:
                self._undo_stack.append(before)
                if len(self._undo_stack) > 30:
                    self._undo_stack.pop(0)
                self._redo_stack.clear()
                self.map_edited.emit()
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
        shown = (self.preview_image if self.preview_image is not None and self.show_preview
                 else self.map_image)
        painter.drawImage(target, shown)
        if self.grid_spacing_m > 0:
            self._paint_grid(painter, target)
        painter.setRenderHint(QPainter.Antialiasing)
        self._paint_global_costmap(painter)
        self._paint_virtual_shapes(painter, target)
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
        if self._mouse_down and self.edit_tool == "wall" and self._stroke_start and self._preview_end:
            a = self._canvas_point(*self.pixel_to_world(*self._stroke_start))
            b = self._canvas_point(*self.pixel_to_world(*self._preview_end))
            if a and b:
                scale = target.width() / max(1, self.map_image.width())
                painter.setPen(QPen(QColor(255, 0, 255, 170), max(2.0, self.wall_thickness_px * scale),
                                    Qt.SolidLine, Qt.SquareCap))
                painter.drawLine(a, b)
                length, angle = self.measure_length(self._stroke_start, self._preview_end)
                painter.setPen(QColor("#4a148c"))
                painter.drawText(b + QPointF(8, -8), f"{length:.2f} m · {angle:.0f}°")
        measure = (self._stroke_start, self._preview_end) if (
            self._mouse_down and self.edit_tool == "measure" and self._stroke_start and self._preview_end
        ) else self.measure_line
        if measure:
            a = self._canvas_point(*self.pixel_to_world(*measure[0]))
            b = self._canvas_point(*self.pixel_to_world(*measure[1]))
            if a and b:
                painter.setPen(QPen(QColor("#00838f"), 2, Qt.DashLine))
                painter.drawLine(a, b)
                painter.setBrush(QBrush(QColor("#00838f")))
                painter.drawEllipse(a, 3, 3)
                painter.drawEllipse(b, 3, 3)
                length, angle = self.measure_length(*measure)
                label = f"{length:.2f} m · {angle:.0f}°"
                box = QRectF(b.x() + 8, b.y() - 20, 8 * len(label), 18)
                painter.setPen(Qt.NoPen)
                painter.setBrush(QBrush(QColor(255, 255, 255, 230)))
                painter.drawRoundedRect(box, 4, 4)
                painter.setPen(QColor("#004d40"))
                painter.drawText(box.adjusted(4, 0, 0, 0), Qt.AlignVCenter, label)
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
                if self.goal_yaw is not None:
                    gx, gy = self.selected_goal
                    tip = self._canvas_point(gx + 0.35 * math.cos(self.goal_yaw), gy + 0.35 * math.sin(self.goal_yaw))
                    if tip:
                        painter.setPen(QPen(QColor("#ff1744"), 3))
                        painter.drawLine(point, tip)
        if self._pose_drag is not None:
            # mũi tên xem trước khi kéo (màu theo công cụ, như RViz)
            x0, y0, x1, y1 = self._pose_drag
            a, b = self._canvas_point(x0, y0), self._canvas_point(x1, y1)
            if a and b:
                color = QColor(self.POSE_TOOL_COLORS.get(self.pose_tool, "#ff1744"))
                painter.setPen(QPen(color, 4))
                painter.setBrush(QBrush(color))
                painter.drawEllipse(a, 6, 6)
                painter.drawLine(a, b)
                ang = math.atan2(b.y() - a.y(), b.x() - a.x())
                for side in (2.6, -2.6):
                    painter.drawLine(b, b + QPointF(12 * math.cos(ang + side), 12 * math.sin(ang + side)))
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

    def _paint_virtual_shapes(self, painter: QPainter, target: QRectF) -> None:
        """Vẽ hình học ảo đè lên map; KHÔNG sửa PGM/costmap runtime."""
        from mecanum_robot.costmap_palette import virtual_polygon_rgb

        if not getattr(self, "virtual_shapes", None) or self.map_image.isNull():
            return
        scale = target.width() / max(1, self.map_image.width())
        for shape in self.virtual_shapes:
            if not getattr(shape, "visible", True) or not getattr(shape, "enabled", True):
                continue
            points = [self._canvas_point(x, y) for x, y in shape.points]
            if any(point is None for point in points):
                continue
            # ADR-074: mọi hình ảo (kể cả line/circle/polygon mở) dùng Virtual
            # Distinct, khác dải màu static/inflation RViz. Byte cost không đổi.
            red, green, blue = virtual_polygon_rgb(shape.cost)
            color = QColor(red, green, blue)
            selected = shape.id == self.selected_virtual_id
            width = max(1.5, (2.0 * getattr(shape, "thickness_m", 0.0) / self.resolution) * scale)
            pen = QPen(QColor("#ffffff") if selected else color,
                       3.0 if selected else max(1.5, min(width, 10.0)),
                       Qt.SolidLine if selected else Qt.DashLine, Qt.RoundCap, Qt.RoundJoin)
            painter.setPen(pen)
            if shape.kind == "circle":
                radius = float(shape.radius_m) / self.resolution * scale
                painter.setBrush(QColor(red, green, blue, 70 if shape.cost >= 253 else 45))
                painter.drawEllipse(points[0], radius, radius)
            elif shape.kind == "line":
                painter.setBrush(Qt.NoBrush)
                painter.drawPolyline(QPolygonF(points))
            elif getattr(shape, "closed", True):
                painter.setBrush(QColor(red, green, blue, 70 if shape.cost >= 253 else 45))
                painter.drawPolygon(QPolygonF(points))
            else:
                painter.setBrush(Qt.NoBrush)
                painter.drawPolyline(QPolygonF(points))
            # nhãn ID + cost tại trọng tâm
            cx = sum(p.x() for p in points) / len(points)
            cy = sum(p.y() for p in points) / len(points)
            text = f"#{shape.id} · {shape.cost}"
            box = QRectF(cx + 4, cy - 18, 9 * len(text), 16)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(QColor(20, 20, 20, 190)))
            painter.drawRoundedRect(box, 3, 3)
            painter.setPen(QColor("#ffffff"))
            painter.drawText(box.adjusted(3, 0, 0, 0), Qt.AlignVCenter, text)
        # đang vẽ
        if self.edit_mode and self.edit_tool in (
                "virtual_line", "virtual_circle", "virtual_rectangle") and self._stroke_start and self._preview_end:
            a = QPointF(*self._stroke_start)
            b = QPointF(*self._preview_end)
            painter.setPen(QPen(QColor("#ffffff"), 2, Qt.DashLine))
            if self.edit_tool == "virtual_circle":
                radius = math.dist(self._stroke_start, self._preview_end)
                painter.drawEllipse(a, radius, radius)
            elif self.edit_tool == "virtual_rectangle":
                painter.drawRect(QRectF(a, b).normalized())
            else:
                painter.drawLine(a, b)
        elif self.edit_mode and self.edit_tool == "virtual_polygon" and self._polygon_points:
            if self._preview_end:
                painter.setPen(QPen(QColor("#ffffff"), 1.5, Qt.DotLine))
                painter.drawLine(QPointF(*self._polygon_points[-1]), QPointF(*self._preview_end))

    def _paint_grid(self, painter: QPainter, target: QRectF) -> None:
        """Lưới theo tọa độ map (m), đường mỗi ``grid_spacing_m``; đậm hơn ở bội 1 m, nhãn ở trục."""
        w, h = self.map_image.width(), self.map_image.height()
        corners = [self.pixel_to_world(px, py) for px, py in ((0, 0), (w, 0), (0, h), (w, h))]
        xs, ys = [c[0] for c in corners], [c[1] for c in corners]
        step = self.grid_spacing_m
        painter.save()
        painter.setClipRect(target)
        for axis in (0, 1):
            lo, hi = (min(xs), max(xs)) if axis == 0 else (min(ys), max(ys))
            k = math.ceil(lo / step)
            while k * step <= hi:
                v = k * step
                major = abs(v - round(v)) < 1e-6
                painter.setPen(QPen(QColor(21, 101, 192, 90 if major else 40), 1.2 if major else 1.0))
                a = (v, min(ys)) if axis == 0 else (min(xs), v)
                b = (v, max(ys)) if axis == 0 else (max(xs), v)
                pa, pb = self._canvas_point(*a), self._canvas_point(*b)
                if pa and pb:
                    painter.drawLine(pa, pb)
                    if major:
                        painter.setPen(QColor(21, 101, 192, 160))
                        painter.drawText((pa if axis == 0 else pa) + QPointF(3, -3 if axis == 0 else -2), f"{v:g}")
                k += 1
        painter.restore()

    @staticmethod
    def _cost_color(value: int) -> QColor:
        # OccupancyGrid represents Nav2 costs as 0..100; ADR-091: cùng LUT RViz/zip
        # với rviz_costmap_byte_rgb() (mapping level -> byte Nav2).
        from mecanum_robot.costmap_palette import costmap_level_rgb
        return QColor(*costmap_level_rgb(value), 185)

    def _costmap_image(self, grid: dict):
        """QImage RGBA của costmap (1 pixel = 1 ô, hàng 0 = phía trên), chỉ dựng lại khi có grid mới.

        ADR-021: trước đây mỗi lần vẽ (~11 Hz) lặp Python qua từng ô ≠ 0 và vẽ một đa giác ⇒ hàng trăm
        ms/khung khi Nav2 chạy. Giờ dựng ảnh bằng numpy một lần/costmap rồi ``drawImage`` có transform.
        """
        key = grid["data"]  # giữ tham chiếu ⇒ so sánh `is` an toàn (id() có thể bị tái dùng)
        cached = getattr(self, "_costmap_cache", None)
        if cached is not None and cached[0] is key:
            return cached[1]
        width, height = int(grid["width"]), int(grid["height"])
        values = np.asarray(grid["data"], dtype=np.int16)
        if width <= 0 or height <= 0 or values.size != width * height:
            return None
        lut = getattr(RouteMapView, "_COST_LUT", None)
        if lut is None:
            lut = np.zeros((101, 4), dtype=np.uint8)
            for level in range(1, 101):
                color = self._cost_color(level)
                lut[level] = (color.red(), color.green(), color.blue(), color.alpha())
            RouteMapView._COST_LUT = lut
        levels = np.clip(values, 0, 100).reshape(height, width)[::-1]  # OccupancyGrid: hàng 0 ở dưới
        rgba = np.ascontiguousarray(lut[levels])
        image = QImage(rgba.data, width, height, 4 * width, QImage.Format_RGBA8888).copy()
        self._costmap_cache = (key, image)
        return image

    def _paint_global_costmap(self, painter: QPainter) -> None:
        grid = self.global_costmap
        if not grid or grid.get("frame_id") != "map":
            return
        image = self._costmap_image(grid)
        if image is None:
            return
        width, height = grid["width"], grid["height"]
        resolution = grid["resolution"]
        ox, oy, yaw = grid["origin"]
        c, s = math.cos(yaw), math.sin(yaw)

        def canvas(lx: float, ly: float):
            return self._canvas_point(ox + c * lx - s * ly, oy + s * lx + c * ly)

        top = height * resolution
        p0, p1, p2 = canvas(0.0, top), canvas(width * resolution, top), canvas(0.0, 0.0)
        if p0 is None or p1 is None or p2 is None:
            return
        transform = QTransform(
            (p1.x() - p0.x()) / width, (p1.y() - p0.y()) / width,
            (p2.x() - p0.x()) / height, (p2.y() - p0.y()) / height,
            p0.x(), p0.y(),
        )
        painter.save()
        painter.setRenderHint(QPainter.SmoothPixmapTransform, False)
        painter.setTransform(transform, True)
        painter.drawImage(0, 0, image)
        painter.restore()


