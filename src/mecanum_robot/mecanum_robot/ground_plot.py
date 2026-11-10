import math
from collections import deque

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QWidget


class GroundPlot(QWidget):
    """Industrial-style, map-frame XY pose and trajectory display."""

    BG = QColor("#101820")
    PANEL = QColor("#18232c")
    GRID = QColor("#293943")
    GRID_MAJOR = QColor("#3a4d58")
    TEXT = QColor("#e6edf1")
    MUTED = QColor("#9aabb5")
    GREEN = QColor("#56d68b")
    AMBER = QColor("#ffb84d")
    CYAN = QColor("#35c8df")

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(320, 300)
        self.setAutoFillBackground(True)
        self.points = deque(maxlen=3000)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.pose_valid = False
        self.accel_x = 0.0
        self.accel_y = 0.0
        self.view_center_x = 0.0
        self.view_center_y = 0.0
        self.view_radius = 2.0

    def set_pose(self, x: float, y: float, theta: float) -> None:
        self.x, self.y, self.theta = float(x), float(y), float(theta)
        self.pose_valid = True
        if not self.points or math.hypot(self.x - self.points[-1][0], self.y - self.points[-1][1]) > 0.01:
            self.points.append((self.x, self.y))
        self._fit_view()
        self.update()

    def set_pose_unavailable(self) -> None:
        """Mark the live map pose unavailable while retaining its history."""
        if self.pose_valid:
            self.pose_valid = False
            self.update()

    def _fit_view(self) -> None:
        if not self.points:
            self.view_center_x, self.view_center_y = self.x, self.y
            self.view_radius = 2.0
            return
        xs = [point[0] for point in self.points]
        ys = [point[1] for point in self.points]
        x_min, x_max = min(xs), max(xs)
        y_min, y_max = min(ys), max(ys)
        self.view_center_x = (x_min + x_max) * 0.5
        self.view_center_y = (y_min + y_max) * 0.5
        span = max(x_max - x_min, y_max - y_min, 3.0)
        self.view_radius = max(1.5, span * 0.58)

    def set_imu_acceleration(self, accel_x: float, accel_y: float) -> None:
        """Update planar acceleration in robot axes: +X front, +Y left."""
        alpha = 0.18
        self.accel_x = (1.0 - alpha) * self.accel_x + alpha * float(accel_x)
        self.accel_y = (1.0 - alpha) * self.accel_y + alpha * float(accel_y)
        self.update()

    def clear_path(self) -> None:
        self.points.clear()
        if self.pose_valid:
            self.points.append((self.x, self.y))
        self._fit_view()
        self.update()

    def world_to_screen(self, x: float, y: float, rect: QRectF) -> QPointF:
        scale = min(rect.width(), rect.height()) / (2.0 * self.view_radius)
        return QPointF(
            rect.center().x() + (x - self.view_center_x) * scale,
            rect.center().y() - (y - self.view_center_y) * scale,
        )

    @staticmethod
    def _nice_step(radius: float) -> float:
        target = max(1e-6, radius / 4.0)
        power = 10.0 ** math.floor(math.log10(target))
        scaled = target / power
        factor = 1.0 if scaled <= 1.0 else 2.0 if scaled <= 2.0 else 5.0 if scaled <= 5.0 else 10.0
        return factor * power

    def _draw_grid(self, painter: QPainter, area: QRectF) -> None:
        step = self._nice_step(self.view_radius)
        x_min, x_max = self.view_center_x - self.view_radius, self.view_center_x + self.view_radius
        y_min, y_max = self.view_center_y - self.view_radius, self.view_center_y + self.view_radius
        first_x = math.ceil(x_min / step) * step
        first_y = math.ceil(y_min / step) * step
        label_font = QFont("DejaVu Sans", 8)
        painter.setFont(label_font)
        value = first_x
        while value <= x_max + step * 0.01:
            point = self.world_to_screen(value, self.view_center_y, area)
            major = abs(value / (step * 2.0) - round(value / (step * 2.0))) < 1e-6
            painter.setPen(QPen(self.GRID_MAJOR if major else self.GRID, 1))
            painter.drawLine(QPointF(point.x(), area.top()), QPointF(point.x(), area.bottom()))
            painter.setPen(self.MUTED)
            painter.drawText(QRectF(point.x() - 35, area.bottom() + 5, 70, 16), Qt.AlignHCenter | Qt.AlignTop, f"{value:g}")
            value += step

        value = first_y
        while value <= y_max + step * 0.01:
            point = self.world_to_screen(self.view_center_x, value, area)
            major = abs(value / (step * 2.0) - round(value / (step * 2.0))) < 1e-6
            painter.setPen(QPen(self.GRID_MAJOR if major else self.GRID, 1))
            painter.drawLine(QPointF(area.left(), point.y()), QPointF(area.right(), point.y()))
            painter.setPen(self.MUTED)
            painter.drawText(QRectF(2, point.y() - 9, area.left() - 8, 18), Qt.AlignRight | Qt.AlignVCenter, f"{value:g}")
            value += step

        if x_min <= 0.0 <= x_max:
            x0 = self.world_to_screen(0.0, self.view_center_y, area).x()
            painter.setPen(QPen(QColor("#607985"), 1.4))
            painter.drawLine(QPointF(x0, area.top()), QPointF(x0, area.bottom()))
        if y_min <= 0.0 <= y_max:
            y0 = self.world_to_screen(self.view_center_x, 0.0, area).y()
            painter.setPen(QPen(QColor("#607985"), 1.4))
            painter.drawLine(QPointF(area.left(), y0), QPointF(area.right(), y0))

    def _draw_scale(self, painter: QPainter, area: QRectF) -> None:
        scale = min(area.width(), area.height()) / (2.0 * self.view_radius)
        target_m = self.view_radius * 0.45
        step = self._nice_step(target_m)
        pixels = step * scale
        if pixels < 30:
            step *= 2.0
            pixels *= 2.0
        if pixels > area.width() * 0.4:
            step *= 0.5
            pixels *= 0.5
        x1, y = area.right() - 14, area.bottom() - 14
        x0 = x1 - pixels
        painter.setPen(QPen(self.TEXT, 2))
        painter.drawLine(QPointF(x0, y), QPointF(x1, y))
        painter.drawLine(QPointF(x0, y - 4), QPointF(x0, y + 4))
        painter.drawLine(QPointF(x1, y - 4), QPointF(x1, y + 4))
        painter.setFont(QFont("DejaVu Sans", 8, QFont.DemiBold))
        painter.setPen(self.TEXT)
        painter.drawText(QRectF(x0 - 12, y - 22, pixels + 24, 16), Qt.AlignCenter, f"{step:g} m")

    def _draw_robot(self, painter: QPainter, area: QRectF) -> None:
        center = self.world_to_screen(self.x, self.y, area)
        scale = min(area.width(), area.height()) / (2.0 * self.view_radius)
        body_length = max(20.0, 0.36 * scale)
        body_width = max(16.0, 0.26 * scale)
        painter.save()
        painter.translate(center)
        painter.rotate(-math.degrees(self.theta))

        body = QPainterPath()
        body.moveTo(body_length * 0.5, 0)
        body.lineTo(body_length * 0.25, -body_width * 0.5)
        body.lineTo(-body_length * 0.5, -body_width * 0.5)
        body.lineTo(-body_length * 0.5, body_width * 0.5)
        body.lineTo(body_length * 0.25, body_width * 0.5)
        body.closeSubpath()
        painter.setBrush(self.AMBER)
        painter.setPen(QPen(QColor("#fff0ce"), 2))
        painter.drawPath(body)
        painter.setBrush(QColor("#24313a"))
        painter.setPen(QPen(QColor("#24313a"), 2))
        for x_pos in (-body_length * 0.30, body_length * 0.30):
            for y_pos in (-body_width * 0.62, body_width * 0.62):
                painter.drawRoundedRect(QRectF(x_pos - 4, y_pos - 6, 8, 12), 2, 2)

        # Local axes are drawn in the robot frame and rotate with map yaw.
        axis_len = max(35.0, body_length * 0.75)
        painter.setFont(QFont("DejaVu Sans", 8, QFont.Bold))
        painter.setPen(QPen(QColor("#ff6b6b"), 2.5))
        painter.drawLine(QPointF(0, 0), QPointF(axis_len, 0))
        painter.drawText(QPointF(axis_len + 2, 4), "+X")
        painter.setPen(QPen(self.GREEN, 2.5))
        painter.drawLine(QPointF(0, 0), QPointF(0, -axis_len))
        painter.drawText(QPointF(3, -axis_len - 2), "+Y")

        accel_magnitude = math.hypot(self.accel_x, self.accel_y)
        if accel_magnitude >= 0.08:
            accel_scale = min(55.0 / accel_magnitude, 14.0)
            end = QPointF(self.accel_x * accel_scale, -self.accel_y * accel_scale)
            painter.setPen(QPen(self.CYAN, 2, Qt.DashLine))
            painter.drawLine(QPointF(0, 0), end)
        painter.restore()

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), self.BG)
        painter.setPen(QPen(QColor("#334650"), 1))
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 5, 5)

        # Compact HMI header with an unambiguous pose validity indicator.
        header = QRectF(8, 8, max(0, self.width() - 16), 34)
        painter.setPen(Qt.NoPen)
        painter.setBrush(self.PANEL)
        painter.drawRoundedRect(header, 4, 4)
        painter.setFont(QFont("DejaVu Sans", 9, QFont.Bold))
        if self.pose_valid:
            painter.setPen(self.GREEN)
            painter.drawText(QRectF(18, 8, 140, 34), Qt.AlignVCenter | Qt.AlignLeft, "●  POSE MAP LIVE")
        else:
            painter.setPen(self.AMBER)
            painter.drawText(QRectF(18, 8, 180, 34), Qt.AlignVCenter | Qt.AlignLeft, "●  CHƯA CÓ POSE MAP")
        painter.setPen(self.MUTED)
        painter.setFont(QFont("DejaVu Sans", 8))
        header_text = "FRAME: map  |  X → phải  Y → lên  |  m" if self.width() >= 500 else "FRAME: map"
        painter.drawText(QRectF(160, 8, max(0, self.width() - 176), 34), Qt.AlignVCenter | Qt.AlignRight,
                         header_text)

        area = QRectF(self.rect()).adjusted(52, 50, -14, -90)
        if area.width() <= 30 or area.height() <= 30:
            return
        painter.setPen(QPen(QColor("#40535d"), 1))
        painter.setBrush(QColor("#0c141a"))
        painter.drawRect(area)
        self._draw_grid(painter, area)

        if len(self.points) > 1:
            path = QPainterPath(self.world_to_screen(*self.points[0], area))
            for point in list(self.points)[1:]:
                path.lineTo(self.world_to_screen(*point, area))
            painter.setPen(QPen(QColor("#247f9b"), 2.5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.drawPath(path)
        if self.points:
            start = self.world_to_screen(*self.points[0], area)
            painter.setPen(QPen(QColor("#10251b"), 1))
            painter.setBrush(self.GREEN)
            painter.drawEllipse(start, 4.5, 4.5)

        if self.pose_valid:
            self._draw_robot(painter, area)
        else:
            painter.setFont(QFont("DejaVu Sans", 9, QFont.DemiBold))
            painter.setPen(self.MUTED)
            painter.drawText(area, Qt.AlignCenter, "Chờ AMCL/SLAM cung cấp pose trong frame map")

        self._draw_scale(painter, area)

        # Readout is separated from the plot so coordinates remain legible.
        footer = QRectF(8, self.height() - 32, max(0, self.width() - 16), 24)
        painter.setPen(Qt.NoPen)
        painter.setBrush(self.PANEL)
        painter.drawRoundedRect(footer, 4, 4)
        painter.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
        if self.pose_valid:
            angle_deg = (math.degrees(self.theta) + 360.0) % 360.0
            painter.setPen(self.TEXT)
            if self.width() >= 500:
                text = f"X  {self.x:+.3f} m     Y  {self.y:+.3f} m     YAW  {angle_deg:06.2f}°"
            else:
                text = f"X {self.x:+.2f}  |  Y {self.y:+.2f}  |  θ {angle_deg:.1f}°"
            painter.drawText(footer.adjusted(8, 0, -8, 0), Qt.AlignVCenter | Qt.AlignLeft, text)
            if self.width() >= 500:
                painter.setFont(QFont("DejaVu Sans", 8))
                painter.setPen(self.CYAN)
                painter.drawText(footer.adjusted(8, 0, -8, 0), Qt.AlignVCenter | Qt.AlignRight,
                                 f"aX {self.accel_x:+.2f}  aY {self.accel_y:+.2f} m/s²")
        else:
            painter.setFont(QFont("DejaVu Sans", 8, QFont.DemiBold))
            painter.setPen(self.AMBER)
            painter.drawText(footer.adjusted(8, 0, -8, 0), Qt.AlignVCenter | Qt.AlignLeft,
                             "POSE UNAVAILABLE — tọa độ cuối chỉ là lịch sử, không phải vị trí hiện tại")
