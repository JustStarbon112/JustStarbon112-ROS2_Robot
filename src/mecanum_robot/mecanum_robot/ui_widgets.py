"""Widget nhẹ cho dashboard (ADR-021): khung camera không gây relayout + đo độ trễ vòng sự kiện Qt."""
from __future__ import annotations

import math
import os
import statistics
import sys
import time

import numpy as np

from PyQt5.QtCore import QPointF, QRect, QSize, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import QSizePolicy, QWidget


class CameraView(QWidget):
    """Vẽ khung camera bằng ``paintEvent`` (giữ tỉ lệ, scale nhanh trong QPainter).

    Khác ``QLabel.setPixmap``: đặt ảnh mới KHÔNG đổi sizeHint ⇒ không ``updateGeometry`` ⇒ không
    relayout cả cửa sổ 10 lần/giây; chỉ vẽ lại đúng vùng của widget. API ``setText/clear/text``
    giống QLabel để code cũ dùng tiếp.
    """

    BACKGROUND = QColor("#111111")
    TEXT_COLOR = QColor("#c9ced6")

    def __init__(self, text: str = "", parent=None):
        super().__init__(parent)
        self._image: QImage | None = None
        self._text = text
        self._dots: list = []            # (x, y, (r, g, b)) theo pixel ảnh gốc
        self._dots_size = (0, 0)
        self._dots_mono = 0.0
        self.dots_max_age_s = 0.6
        self.setAttribute(Qt.WA_OpaquePaintEvent, True)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(320, 240)

    def sizeHint(self) -> QSize:  # noqa: N802 (Qt API)
        return QSize(640, 480)

    def setImage(self, image: QImage) -> None:  # noqa: N802 (giống Qt)
        if image is None or image.isNull():
            return
        self._image = image
        self._text = ""
        self.update()

    def setText(self, text: str) -> None:  # noqa: N802
        self._text = text
        if text:
            self._image = None
        self.update()

    def text(self) -> str:
        return self._text

    def clear(self) -> None:
        self._image = None
        self._text = ""
        self.update()

    def setOverlayPoints(self, dots, image_size=(640, 480)) -> None:  # noqa: N802
        """Chấm LiDAR vẽ chồng lên khung hiện tại (ảnh vẫn cập nhật theo fps camera). ``[]`` ⇒ tắt."""
        self._dots = list(dots or [])
        self._dots_size = (int(image_size[0]), int(image_size[1]))
        self._dots_mono = time.monotonic()
        self.update()

    def overlay_points_active(self) -> bool:
        return bool(self._dots) and time.monotonic() - self._dots_mono <= self.dots_max_age_s

    def has_image(self) -> bool:
        return self._image is not None

    def image_rect(self) -> QRect:
        """Hình chữ nhật (giữ tỉ lệ, căn giữa) mà ảnh hiện tại chiếm trong widget."""
        if self._image is None:
            return QRect()
        size = self._image.size().scaled(self.size(), Qt.KeepAspectRatio)
        x = (self.width() - size.width()) // 2
        y = (self.height() - size.height()) // 2
        return QRect(x, y, size.width(), size.height())

    def paintEvent(self, _event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.fillRect(self.rect(), self.BACKGROUND)
        if self._image is not None:
            rect = self.image_rect()
            painter.drawImage(rect, self._image)
            if self.overlay_points_active() and self._dots_size[0] > 0:
                painter.setRenderHint(QPainter.Antialiasing, True)
                painter.setPen(Qt.NoPen)
                sx = rect.width() / self._dots_size[0]
                sy = rect.height() / self._dots_size[1]
                r = max(2.0, 3.0 * min(sx, sy))
                for x, y, (cr, cg, cb) in self._dots:
                    painter.setBrush(QColor(cr, cg, cb))
                    painter.drawEllipse(QPointF(rect.x() + x * sx, rect.y() + y * sy), r, r)
        elif self._text:
            painter.setPen(self.TEXT_COLOR)
            painter.drawText(self.rect().adjusted(8, 8, -8, -8), Qt.AlignCenter | Qt.TextWordWrap, self._text)
        painter.end()


class UiLagProbe:
    """Đo độ trễ vòng sự kiện GUI: QTimer chu kỳ ``period_ms``; trễ = thời gian thực - chu kỳ.

    Bật bằng ``MECANUM_UI_PROFILE=1`` (mặc định TẮT). Mỗi ``report_s`` giây in
    ``[ui-lag] p50/p95/max`` ra stderr. Trễ p95 cao ⇒ luồng GUI bị chặn (vẽ/relayout nặng).
    """

    def __init__(self, parent=None, period_ms: int = 50, report_s: float = 10.0, sink=None):
        self.period_s = period_ms / 1000.0
        self.report_s = report_s
        self.samples: list[float] = []
        self._last = None
        self._last_report = time.monotonic()
        self._sink = sink or (lambda line: print(line, file=sys.stderr, flush=True))
        self.timer = QTimer(parent)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.setInterval(period_ms)
        self.timer.timeout.connect(self._tick)

    @staticmethod
    def enabled() -> bool:
        return os.environ.get("MECANUM_UI_PROFILE", "0") == "1"

    def start(self) -> None:
        self._last = time.monotonic()
        self.timer.start()

    def _tick(self) -> None:
        now = time.monotonic()
        if self._last is not None:
            self.samples.append(max(0.0, (now - self._last - self.period_s) * 1000.0))
        self._last = now
        if now - self._last_report >= self.report_s and self.samples:
            self._sink(self.summary_line())
            self.samples.clear()
            self._last_report = now

    def summary_line(self) -> str:
        s = sorted(self.samples)
        p95 = s[min(len(s) - 1, int(0.95 * len(s)))]
        return (f"[ui-lag] n={len(s)} p50={statistics.median(s):.1f} ms "
                f"p95={p95:.1f} ms max={s[-1]:.1f} ms")


# ---------------------------------------------------------------- khung chat trợ lý AI (ADR-031)
CHAT_STYLES = {
    # vai trò: (nền bong bóng, chữ, căn, nhãn) — kiểu ChatGPT/Claude: tin người là bong bóng xám bên phải,
    # tin AI là chữ thường cạnh avatar (không khung), tin hệ thống là viên nhỏ ở giữa.
    "user": ("#f1f3f5", "#1f2328", "right", "Bạn"),
    "voice": ("#eef2ff", "#1f2328", "right", "Bạn · giọng nói"),
    "ai": ("transparent", "#1f2328", "left", "Robot Mecanum"),
    "action": ("transparent", "#1f2328", "left", "Robot Mecanum"),
    "warn": ("#fff7ed", "#7c2d12", "left", "Robot Mecanum"),
    "system": ("#f3f4f6", "#6b7280", "center", ""),
}
CHAT_TAGS = {"action": ("Hành động", "#047857", "#d1fae5"), "warn": ("Cảnh báo", "#b45309", "#fef3c7"),
             "voice": ("● giọng nói", "#4338ca", "#e0e7ff")}
CHAT_FONT = "DejaVu Sans"


def _escape(text: str) -> str:
    return (str(text).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\n", "<br>"))


class AvatarDot(QWidget):
    """Avatar tròn của trợ lý (gradient tím–xanh + ngôi sao) vẽ bằng QPainter — không dùng emoji (WSLg thiếu font)."""

    def __init__(self, size: int = 30, parent=None):
        super().__init__(parent)
        self.setFixedSize(size, size)

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtGui import QFont, QLinearGradient
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        g = QLinearGradient(0, 0, self.width(), self.height())
        g.setColorAt(0.0, QColor("#7c3aed"))
        g.setColorAt(1.0, QColor("#2563eb"))
        p.setPen(Qt.NoPen)
        p.setBrush(g)
        p.drawEllipse(self.rect().adjusted(1, 1, -1, -1))
        p.setPen(QColor("white"))
        f = QFont(CHAT_FONT)
        f.setPixelSize(int(self.height() * 0.5))
        f.setBold(True)
        p.setFont(f)
        p.drawText(self.rect(), Qt.AlignCenter, "✦")
        p.end()


class MicButton(QWidget):
    """Nút micro hình micro (vẽ bằng QPainter). Tắt: nền xám, micro đen. Bật: nền đỏ, micro trắng, vòng sáng nhịp theo
    mức âm. API giống QPushButton checkable: ``isChecked/setChecked/toggled``."""

    from PyQt5.QtCore import pyqtSignal as _sig
    toggled = _sig(bool)
    del _sig

    def __init__(self, size: int = 42, parent=None):
        super().__init__(parent)
        self._checked = False
        self._hover = False
        self._level = 0.0
        self._phase = 0.0
        self.setFixedSize(size + 12, size + 12)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip("Bật micro: robot luôn lắng nghe. Bấm lại để tắt.")
        self._timer = QTimer(self)
        self._timer.setInterval(50)
        self._timer.timeout.connect(self._tick)

    def isChecked(self) -> bool:  # noqa: N802
        return self._checked

    def setChecked(self, on: bool) -> None:  # noqa: N802
        on = bool(on)
        if on == self._checked:
            return
        self._checked = on
        self._timer.start() if on else self._timer.stop()
        self.update()
        self.toggled.emit(on)

    def setCheckable(self, _on: bool) -> None:  # noqa: N802 — tương thích QPushButton
        pass

    def setText(self, _text: str) -> None:  # noqa: N802 — tương thích code cũ (biểu tượng tự vẽ)
        pass

    def setLevel(self, level: float) -> None:  # noqa: N802
        self._level = max(0.0, min(1.0, float(level)))

    def _tick(self) -> None:
        self._phase = (self._phase + 0.08) % 1.0
        self._level *= 0.85
        self.update()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton and self.rect().contains(event.pos()):
            self.setChecked(not self._checked)

    def enterEvent(self, _event) -> None:  # noqa: N802
        self._hover = True
        self.update()

    def leaveEvent(self, _event) -> None:  # noqa: N802
        self._hover = False
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtCore import QRectF
        from PyQt5.QtGui import QPainterPath, QPen
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        c = QRectF(self.rect()).center()
        r = (min(self.width(), self.height()) - 12) / 2.0
        if self._checked:                                   # vòng sáng nhịp + theo mức âm
            halo = r + 3 + 5 * max(self._level, 0.35 + 0.35 * abs(1 - 2 * self._phase))
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(239, 68, 68, 60))
            p.drawEllipse(c, halo, halo)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#ef4444" if self._checked else ("#e5e7eb" if self._hover else "#f1f3f5")))
        p.drawEllipse(c, r, r)
        ink = QColor("white" if self._checked else "#1f2328")
        s = r / 21.0                                        # micro trong ô 42 px
        body = QRectF(c.x() - 5 * s, c.y() - 12 * s, 10 * s, 16 * s)
        p.setBrush(ink)
        p.drawRoundedRect(body, 5 * s, 5 * s)
        pen = QPen(ink, 2.2 * s)
        pen.setCapStyle(Qt.RoundCap)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        arc = QPainterPath()
        arc.moveTo(c.x() - 9 * s, c.y() - 3 * s)
        arc.cubicTo(c.x() - 9 * s, c.y() + 10 * s, c.x() + 9 * s, c.y() + 10 * s, c.x() + 9 * s, c.y() - 3 * s)
        p.drawPath(arc)
        p.drawLine(QPointF(c.x(), c.y() + 7 * s), QPointF(c.x(), c.y() + 12 * s))
        p.drawLine(QPointF(c.x() - 5 * s, c.y() + 12 * s), QPointF(c.x() + 5 * s, c.y() + 12 * s))
        p.end()


class SendButton(QWidget):
    """Nút gửi tròn mũi tên lên (kiểu ChatGPT): đen khi có chữ, xám khi ô nhập trống."""

    from PyQt5.QtCore import pyqtSignal as _sig
    clicked = _sig()
    del _sig

    def __init__(self, size: int = 36, parent=None):
        super().__init__(parent)
        self.setFixedSize(size, size)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip("Gửi (Enter)")
        self.active = False

    def setActive(self, on: bool) -> None:  # noqa: N802
        if bool(on) != self.active:
            self.active = bool(on)
            self.update()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton and self.rect().contains(event.pos()):
            self.clicked.emit()

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtGui import QPen
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#111827" if self.active else "#d1d5db"))
        p.drawEllipse(self.rect().adjusted(1, 1, -1, -1))
        pen = QPen(QColor("white"), 2.4)
        pen.setCapStyle(Qt.RoundCap)
        pen.setJoinStyle(Qt.RoundJoin)
        p.setPen(pen)
        cx, cy, h = self.width() / 2.0, self.height() / 2.0, self.height() * 0.22
        p.drawLine(QPointF(cx, cy + h), QPointF(cx, cy - h))
        p.drawLine(QPointF(cx - h * 0.8, cy - h * 0.2), QPointF(cx, cy - h))
        p.drawLine(QPointF(cx + h * 0.8, cy - h * 0.2), QPointF(cx, cy - h))
        p.end()


class WaveformView(QWidget):
    """Biểu đồ sóng giọng nói (thanh cuộn, đối xứng giữa): xanh = bạn đang nói, tím = AI đang đọc.

    Nhận mức 0..1 từ ``/ai/voice/level`` (``push``); không có dữ liệu thì thanh tự hạ dần. Vẽ QPainter, ~25 Hz.
    """

    COLORS = {0: ("#2563eb", "#60a5fa", "Bạn đang nói"), 1: ("#7c3aed", "#a78bfa", "Trợ lý đang trả lời")}

    def __init__(self, bars: int = 56, parent=None):
        from collections import deque
        super().__init__(parent)
        self.bars = deque([0.0] * bars, maxlen=bars)
        self.source = 0
        self.idle_text = "Đang lắng nghe…"
        self._last_push = 0.0
        self.setFixedHeight(64)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._timer = QTimer(self)
        self._timer.setInterval(40)
        self._timer.timeout.connect(self._decay)

    def showEvent(self, event) -> None:  # noqa: N802
        self._timer.start()
        super().showEvent(event)

    def hideEvent(self, event) -> None:  # noqa: N802
        self._timer.stop()
        super().hideEvent(event)

    def push(self, source: int, values) -> None:
        self.source = 1 if int(source) == 1 else 0
        for v in values:
            self.bars.append(max(0.0, min(1.0, float(v))))
        self._last_push = time.monotonic()
        self.update()

    def active(self) -> bool:
        return time.monotonic() - self._last_push < 0.4 and max(self.bars) > 0.05

    def _decay(self) -> None:
        if time.monotonic() - self._last_push > 0.15:
            self.bars.append(self.bars[-1] * 0.5)
            self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtCore import QRectF
        from PyQt5.QtGui import QFont, QLinearGradient
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#f8fafc"))
        p.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 16, 16)
        dark, light, label = self.COLORS[self.source]
        text_w = 150
        f = QFont(CHAT_FONT)
        f.setPixelSize(12)
        p.setFont(f)
        p.setPen(QColor(dark if self.active() else "#6b7280"))
        p.drawText(QRectF(14, 0, text_w, self.height()), Qt.AlignVCenter | Qt.AlignLeft,
                   label if self.active() else self.idle_text)
        p.setPen(Qt.NoPen)
        left, right = text_w + 18, self.width() - 14
        n = len(self.bars)
        step = max(3.0, (right - left) / n)
        bw = step * 0.55
        mid = self.height() / 2.0
        g = QLinearGradient(0, 8, 0, self.height() - 8)
        g.setColorAt(0.0, QColor(light))
        g.setColorAt(0.5, QColor(dark))
        g.setColorAt(1.0, QColor(light))
        p.setBrush(g)
        for i, v in enumerate(self.bars):
            x = left + i * step
            if x + bw > right:
                break
            h = max(3.0, v * (self.height() - 18))
            p.drawRoundedRect(QRectF(x, mid - h / 2, bw, h), bw / 2, bw / 2)
        p.end()


class ToggleSwitch(QWidget):
    """Công tắc gạt (rãnh + núm tròn) kèm nhãn, API giống QCheckBox: ``isChecked/setChecked/toggled/setToolTip``."""

    from PyQt5.QtCore import pyqtSignal as _sig
    toggled = _sig(bool)
    del _sig

    def __init__(self, text: str, parent=None):
        from PyQt5.QtGui import QFont, QFontMetrics
        super().__init__(parent)
        self.text = text
        self._checked = False
        self._font = QFont(CHAT_FONT)
        self._font.setPixelSize(11)
        self.setFixedSize(34 + QFontMetrics(self._font).horizontalAdvance(text) + 6, 20)
        self.setCursor(Qt.PointingHandCursor)

    def isChecked(self) -> bool:  # noqa: N802
        return self._checked

    def setChecked(self, on: bool) -> None:  # noqa: N802
        on = bool(on)
        if on != self._checked:
            self._checked = on
            self.update()
            self.toggled.emit(on)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton and self.rect().contains(event.pos()):
            self.setChecked(not self._checked)

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtCore import QRectF
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#10a37f" if self._checked else "#d1d5db"))
        p.drawRoundedRect(QRectF(0, 3, 28, 14), 7, 7)
        p.setBrush(QColor("white"))
        p.drawEllipse(QPointF(21 if self._checked else 7, 10), 5.5, 5.5)
        p.setPen(QColor("#4b5563"))
        p.setFont(self._font)
        p.drawText(QRectF(34, 0, self.width() - 34, self.height()), Qt.AlignVCenter | Qt.AlignLeft, self.text)
        p.end()


class ChatView(QWidget):
    """Khung chat kiểu ChatGPT/Claude: cột giữa rộng tối đa ~780 px, tin AI là chữ cạnh avatar, tin người là bong bóng xám
    bên phải, chỉ báo "đang suy nghĩ" 3 chấm động, màn hình chào khi chưa có tin. Tối đa ``max_messages`` (bỏ tin cũ) ⇒
    không lag. Stylesheet đặt riêng từng widget (không app-wide — ADR-021). ``appendPlainText`` giữ tương thích code cũ.
    """

    def __init__(self, max_messages: int = 150, parent=None):
        from PyQt5.QtWidgets import QHBoxLayout, QLabel, QScrollArea, QVBoxLayout
        super().__init__(parent)
        self.max_messages = max_messages
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(0)
        self.scroll.setStyleSheet("QScrollArea{background:#ffffff;border:none}"
                                  "QScrollBar:vertical{width:8px;background:transparent}"
                                  "QScrollBar::handle:vertical{background:#d1d5db;border-radius:4px;min-height:30px}"
                                  "QScrollBar::add-line,QScrollBar::sub-line{height:0}")
        self.inner = QWidget()
        self.inner.setStyleSheet("background:#ffffff")
        center = QHBoxLayout(self.inner)
        center.setContentsMargins(0, 0, 0, 0)
        self.column_widget = QWidget()
        self.column_widget.setMaximumWidth(800)
        center.addStretch(1)
        center.addWidget(self.column_widget, 100)
        center.addStretch(1)
        self.column = QVBoxLayout(self.column_widget)
        self.column.setContentsMargins(18, 18, 18, 18)
        self.column.setSpacing(14)
        self.greeting = QLabel(
            f"<div style='font-family:{CHAT_FONT}'><span style='font-size:22px;font-weight:600;color:#1f2328'>"
            "Chào bạn, mình là Robot Mecanum</span><br><br><span style='font-size:13px;color:#6b7280'>"
            "Nhắn tin hoặc bấm micro để nói với mình. Ví dụ: đi thẳng tới khi gặp vật cản · sang trái 30 cm · "
            "phía trước có gì? · Pi của bạn làm gì?</span></div>")
        self.greeting.setAlignment(Qt.AlignCenter)
        self.greeting.setWordWrap(True)
        self.column.addStretch(1)
        self.column.addWidget(self.greeting)
        self.column.addStretch(1)
        self.typing_row = self._build_typing_row()
        self.column.addWidget(self.typing_row)
        self.typing_row.hide()
        self.scroll.setWidget(self.inner)
        outer.addWidget(self.scroll)
        self.scroll.verticalScrollBar().rangeChanged.connect(
            lambda _lo, hi: self.scroll.verticalScrollBar().setValue(hi))
        self.rows: list = []
        self._typing_timer = QTimer(self)
        self._typing_timer.setInterval(350)
        self._typing_timer.timeout.connect(self._typing_step)
        self._typing_n = 0

    def _build_typing_row(self) -> QWidget:
        from PyQt5.QtWidgets import QHBoxLayout, QLabel
        row = QWidget()
        line = QHBoxLayout(row)
        line.setContentsMargins(0, 0, 0, 0)
        line.setSpacing(10)
        line.addWidget(AvatarDot(), 0, Qt.AlignTop)
        self.typing_label = QLabel()
        self.typing_label.setStyleSheet(f"color:#6b7280;font-family:'{CHAT_FONT}';font-size:13px")
        line.addWidget(self.typing_label, 1)
        return row

    def _typing_step(self) -> None:
        self._typing_n = (self._typing_n + 1) % 4
        dots = "".join("●" if i < self._typing_n else "○" for i in range(3))
        self.typing_label.setText(f"Đang suy nghĩ  {dots}")

    def show_typing(self, on: bool) -> None:
        if on:
            self._typing_n = 0
            self._typing_step()
            self.typing_row.show()
            self._typing_timer.start()
        else:
            self._typing_timer.stop()
            self.typing_row.hide()

    def typing(self) -> bool:
        return not self.typing_row.isHidden()

    def add(self, role: str, text: str, meta: str = "") -> None:
        from PyQt5.QtWidgets import QHBoxLayout, QLabel, QVBoxLayout
        bg, fg, align, name = CHAT_STYLES.get(role, CHAT_STYLES["ai"])
        if role != "system":
            self.greeting.hide()
        stamp = time.strftime("%H:%M")
        safe = _escape(text)
        row = QWidget()
        line = QHBoxLayout(row)
        line.setContentsMargins(0, 0, 0, 0)
        line.setSpacing(10)
        tag = CHAT_TAGS.get(role)
        tag_html = (f"<span style='background:{tag[2]};color:{tag[1]};font-size:10px;font-weight:600'>&nbsp;{tag[0]}&nbsp;</span>"
                    "&nbsp;&nbsp;" if tag else "")
        meta_html = f"<span style='color:#9ca3af;font-size:10px'>{stamp}{(' · ' + _escape(meta)) if meta else ''}</span>"
        if role == "system":
            pill = QLabel(f"{safe} · {stamp}")
            pill.setStyleSheet(f"QLabel{{background:{bg};color:{fg};border-radius:10px;padding:3px 12px;"
                               f"font-family:'{CHAT_FONT}';font-size:11px}}")
            line.addStretch(1)
            line.addWidget(pill)
            line.addStretch(1)
        elif align == "right":
            bubble = QLabel(f"{tag_html}<span style='font-size:13px'>{safe}</span><br>{meta_html}")
            bubble.setTextFormat(Qt.RichText)
            bubble.setWordWrap(True)
            bubble.setTextInteractionFlags(Qt.TextSelectableByMouse)
            bubble.setStyleSheet(f"QLabel{{background:{bg};color:{fg};border-radius:18px;padding:10px 16px;"
                                 f"font-family:'{CHAT_FONT}'}}")
            bubble.setMaximumWidth(560)
            line.addStretch(1)
            line.addWidget(bubble)
        else:
            line.addWidget(AvatarDot(), 0, Qt.AlignTop)
            body = QVBoxLayout()
            body.setSpacing(2)
            head = QLabel(f"<span style='font-weight:600;color:#1f2328;font-size:12px'>{name}</span>&nbsp;&nbsp;{meta_html}")
            head.setStyleSheet(f"font-family:'{CHAT_FONT}'")
            text_label = QLabel(f"{tag_html}<span style='font-size:13px;line-height:150%'>{safe}</span>")
            text_label.setTextFormat(Qt.RichText)
            text_label.setWordWrap(True)
            text_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            style = f"QLabel{{color:{fg};font-family:'{CHAT_FONT}';background:{bg};"
            if role == "warn":
                style += "border-left:3px solid #f59e0b;border-radius:8px;padding:8px 12px;"
            text_label.setStyleSheet(style + "}")
            body.addWidget(head)
            body.addWidget(text_label)
            line.addLayout(body, 1)
        self.column.insertWidget(self.column.indexOf(self.typing_row), row)
        self.rows.append(row)
        while len(self.rows) > self.max_messages:
            old = self.rows.pop(0)
            self.column.removeWidget(old)
            old.deleteLater()

    def appendPlainText(self, text: str) -> None:  # noqa: N802 — tương thích QPlainTextEdit cũ
        text = str(text)
        if text.startswith("AI: "):
            self.add("ai", text[4:])
        elif text.startswith("Bạn: "):
            self.add("user", text[5:])
        else:
            self.add("system", text.strip("— "))


# ---------------------------------------------------------------- tab Trợ lý AI: "Robot Mecanum đang thấy gì" + bản đồ (ADR-037)
CARD_RADIUS = 16
_BOX_COLORS = ("#22c55e", "#3b82f6", "#f59e0b", "#ec4899", "#14b8a6", "#a855f7", "#ef4444", "#84cc16")


def yolo_box_to_input(box_px, yolo_input) -> tuple[float, float, float, float]:
    """Hộp trên ảnh gốc ⇒ toạ độ trên ảnh đầu vào YOLO (letterbox): x' = x·r + pad (đúng phép biến đổi của letterbox)."""
    _size, r, pad = yolo_input
    x1, y1, x2, y2 = box_px
    return (x1 * r + pad[0], y1 * r + pad[1], x2 * r + pad[0], y2 * r + pad[1])


def pipeline_steps(status: dict, scene: dict) -> list[str]:
    """Chip các bước từ ảnh camera tới kết quả AI đọc (theo số đo thật của scene_perception)."""
    size = (scene or {}).get("image_size") or [640, 480]
    q = (scene or {}).get("quality") or {}
    steps = [f"{size[0]}×{size[1]}"]
    if q.get("luma") is not None:
        verdict = (scene or {}).get("image_quality") or "tốt"
        steps.append(f"sáng {q['luma']:.0f} · " + ("nét ✓" if verdict == "tốt" else verdict))
    if q.get("enhanced"):
        steps.append("tăng sáng (ảnh tối)")
    lb = (scene or {}).get("yolo_input")
    steps.append(f"letterbox {lb[0] if lb else 640} · viền 114")
    device = "GPU" if (status or {}).get("gpu") else "CPU"
    ms = (status or {}).get("model_ms")
    steps.append(f"YOLO {device}" + (f" {ms:.0f} ms" if isinstance(ms, (int, float)) else ""))
    objs = (scene or {}).get("objects") or []
    raw = (status or {}).get("raw_detections", (scene or {}).get("raw_detections"))
    pre = (status or {}).get("prefilter_detections", (scene or {}).get("prefilter_detections"))
    confirmed = (status or {}).get("confirmed_detections", (scene or {}).get("confirmed_detections"))
    if raw is not None and pre is not None and confirmed is not None:
        steps.append(f"{int(raw)} raw → {int(pre)} pre → {int(confirmed)} xác nhận → {len(objs)} vật")
    else:
        steps.append((f"{int(raw)} detection → " if raw is not None else "") + f"{len(objs)} vật (xác nhận 2/3 khung)")
    lidar = (scene or {}).get("lidar") or {}
    if lidar.get("count"):
        steps.append(f"LiDAR {lidar['count']} điểm · gần nhất {lidar['nearest']['d']:.2f} m")
    elif scene and "lidar" in scene:
        steps.append("LiDAR: chưa có điểm trong khung")
    return steps


def caption_text(scene: dict) -> str:
    """Câu dưới khung YOLO: phân biệt không detection với detection bị lọc; LiDAR vẫn báo khoảng cách."""
    summary = str((scene or {}).get("summary", ""))
    near = ((scene or {}).get("lidar") or {}).get("nearest")
    if not (scene or {}).get("objects") and near:
        raw = (scene or {}).get("raw_detections")
        reasons = (scene or {}).get("filter_reasons") or {}
        if raw == 0:
            why = "YOLO không phát hiện vật nào"
        elif raw is not None and int(raw) > 0:
            why = "YOLO có detection nhưng chưa xác nhận"
            if reasons.get("not_confirmed"):
                why += " (chưa đủ khung xác nhận)"
            elif reasons.get("low_score"):
                why += " (score thấp)"
            elif reasons.get("tiny_box"):
                why += " (box quá nhỏ)"
            elif reasons.get("outdoor_class"):
                why += " (lớp bị lọc)"
        else:
            why = "YOLO chưa gọi được tên vật"
        return f"có vật cách mũi xe {near['d']:.2f} m (LiDAR, {near.get('side', 'giữa')} khung) — {why}."
    return summary


def lidar_dot_color(d: float) -> str:
    """Màu chấm LiDAR theo khoảng cách tới mũi xe."""
    return "#ef4444" if d < 0.5 else ("#f59e0b" if d < 1.5 else "#22c55e")


class YoloView(CameraView):
    """Ảnh ĐẦU VÀO YOLO (sau tiền xử lý) + hộp/nhãn tiếng Việt + chip các bước + câu Robot Mecanum đọc được. Bo góc, không tiêu đề."""

    BACKGROUND = QColor("#0f172a")
    TEXT_COLOR = QColor("#94a3b8")

    def __init__(self, parent=None):
        super().__init__("Đang chờ khung YOLO… (bật nhận diện: MECANUM_PERCEPTION=1)", parent)
        self.setAttribute(Qt.WA_OpaquePaintEvent, False)
        self.setMinimumSize(280, 220)
        self.scene: dict = {}
        self.scene_mono = 0.0
        self.status: dict = {}

    def setScene(self, scene: dict) -> None:  # noqa: N802
        self.scene, self.scene_mono = dict(scene or {}), time.monotonic()
        self.update()

    def setStatus(self, status: dict) -> None:  # noqa: N802
        self.status = dict(status or {})
        self.update()

    def sizeHint(self) -> QSize:  # noqa: N802
        return QSize(420, 420)

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtCore import QRectF
        from PyQt5.QtGui import QFont, QFontMetrics, QPainterPath, QPen
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        outer = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        clip = QPainterPath()
        clip.addRoundedRect(outer, CARD_RADIUS, CARD_RADIUS)
        p.setClipPath(clip)
        p.fillRect(self.rect(), self.BACKGROUND)
        font = QFont(CHAT_FONT)
        font.setPixelSize(11)
        p.setFont(font)
        fm = QFontMetrics(font)
        if self._image is None:
            p.setPen(self.TEXT_COLOR)
            p.drawText(self.rect().adjusted(16, 16, -16, -16), Qt.AlignCenter | Qt.TextWordWrap, self._text)
            p.end()
            return
        rect = QRectF(self.image_rect())
        p.drawImage(rect, self._image)
        fresh = time.monotonic() - self.scene_mono < 2.0
        lb = self.scene.get("yolo_input") if fresh else None
        if lb:
            s = rect.width() / max(1.0, float(self._image.width()))
            # 2026-11-19: chấm LiDAR chiếu vào ảnh (cùng hiệu chuẩn camera↔LiDAR) + khoảng cách tới mũi xe ở chấm gần nhất.
            lidar = self.scene.get("lidar") or {}
            p.setPen(Qt.NoPen)
            for pt in lidar.get("points") or []:
                try:
                    x, y, _x2, _y2 = yolo_box_to_input((pt[0], pt[1], pt[0], pt[1]), lb)
                    p.setBrush(QColor(lidar_dot_color(float(pt[2]))))
                except (TypeError, ValueError, IndexError):
                    continue
                p.drawEllipse(QPointF(rect.x() + x * s, rect.y() + y * s), 3.2, 3.2)
            near = lidar.get("nearest")
            if near:
                try:
                    x, y, _x2, _y2 = yolo_box_to_input((near["u"], near["v"], near["u"], near["v"]), lb)
                    cx, cy = rect.x() + x * s, rect.y() + y * s
                    p.setPen(QPen(QColor("white"), 2.0))
                    p.setBrush(Qt.NoBrush)
                    p.drawEllipse(QPointF(cx, cy), 7.0, 7.0)
                    text = f"LiDAR {near['d']:.2f} m"
                    tw, th = fm.horizontalAdvance(text) + 12, fm.height() + 6
                    pill = QRectF(min(cx + 10, rect.right() - tw - 2), max(rect.y() + 2, cy - th - 10), tw, th)
                    p.setPen(Qt.NoPen)
                    p.setBrush(QColor(lidar_dot_color(float(near["d"]))))
                    p.drawRoundedRect(pill, th / 2, th / 2)
                    p.setPen(QColor("white"))
                    p.drawText(pill, Qt.AlignCenter, text)
                except (KeyError, TypeError, ValueError):
                    pass
            for i, o in enumerate(self.scene.get("objects") or []):
                try:
                    x1, y1, x2, y2 = yolo_box_to_input(o["box_px"], lb)
                except (KeyError, TypeError, ValueError):
                    continue
                color = QColor(_BOX_COLORS[sum(map(ord, str(o.get("label", "")))) % len(_BOX_COLORS)])
                box = QRectF(rect.x() + x1 * s, rect.y() + y1 * s, (x2 - x1) * s, (y2 - y1) * s)
                p.setPen(QPen(color, 2.0))
                p.setBrush(Qt.NoBrush)
                p.drawRoundedRect(box, 6, 6)
                dist = o.get("distance_m")
                text = f"{o.get('label_vi') or o.get('label')}" + (f" · {dist:.1f} m" if isinstance(dist, (int, float)) else "") \
                    + f" · {o.get('score', 0) * 100:.0f}%"
                tw, th = fm.horizontalAdvance(text) + 12, fm.height() + 6
                pill = QRectF(box.x(), max(rect.y() + 2, box.y() - th - 3), tw, th)
                p.setPen(Qt.NoPen)
                p.setBrush(color)
                p.drawRoundedRect(pill, th / 2, th / 2)
                p.setPen(QColor("white"))
                p.drawText(pill, Qt.AlignCenter, text)
        # chip các bước tiền xử lý → YOLO (trên cùng)
        x, y = 10.0, 10.0
        for i, step in enumerate(pipeline_steps(self.status, self.scene if fresh else {})):
            label = ("→ " if i else "") + step
            w = fm.horizontalAdvance(label) + 14
            if x + w > self.width() - 10:
                x, y = 10.0, y + fm.height() + 10
            chip = QRectF(x, y, w, fm.height() + 6)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(15, 23, 42, 185))
            p.drawRoundedRect(chip, chip.height() / 2, chip.height() / 2)
            p.setPen(QColor("#e2e8f0"))
            p.drawText(chip, Qt.AlignCenter, label)
            x += w + 6
        # câu Robot Mecanum đọc được (dưới cùng)
        summary = caption_text(self.scene) if fresh else "Chưa có kết quả YOLO mới."
        if summary:
            text = "Mình thấy: " + summary
            box = QRectF(10, self.height() - 10 - (fm.height() * 2 + 12), self.width() - 20, fm.height() * 2 + 12)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(15, 23, 42, 200))
            p.drawRoundedRect(box, 12, 12)
            p.setPen(QColor("#f8fafc"))
            p.drawText(box.adjusted(10, 4, -10, -4), Qt.AlignVCenter | Qt.AlignLeft | Qt.TextWordWrap,
                       fm.elidedText(text, Qt.ElideRight, int(box.width() - 20) * 2))
        p.end()


class MapMirrorView(QWidget):
    """Bản đồ chuẩn hoá giống tab Điều khiển & Camera: vẽ lại chính ``RouteMapView`` (map, costmap, robot, plan, đích) 4 lần/s khi
    đang hiện — không nhân đôi logic cập nhật. Bo góc, không tiêu đề."""

    def __init__(self, source=None, parent=None, status_text=None):
        """``source``: widget bản đồ hoặc hàm trả về widget đó (tab Điều khiển có thể dựng sau tab AI).
        ``status_text``: hàm trả chữ hướng dẫn khi tab Điều khiển đang ẨN bản đồ (chưa bật AMCL / chọn khác map AMCL)."""
        super().__init__(parent)
        self._source = source
        self.status_text = status_text
        self.hidden_text = "Chọn bản đồ và bật AMCL để hiện bản đồ chuẩn hóa"
        self._pix = None
        self.setMinimumSize(280, 220)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._timer = QTimer(self)
        self._timer.setInterval(250)
        self._timer.timeout.connect(self.refresh)

    def showEvent(self, event) -> None:  # noqa: N802
        self._timer.start()
        self.refresh()
        super().showEvent(event)

    def hideEvent(self, event) -> None:  # noqa: N802
        self._timer.stop()
        super().hideEvent(event)

    @property
    def source(self):
        return self._source() if callable(self._source) and not isinstance(self._source, QWidget) else self._source

    def refresh(self) -> None:
        source = self.source
        if source is None or source.isHidden():
            # Giống tab Điều khiển: bản đồ chỉ hiện khi AMCL đã nạp đúng map đang chọn (không hiện map vừa lưu sau SLAM).
            self._pix = None
            if callable(self.status_text):
                try:
                    self.hidden_text = str(self.status_text() or self.hidden_text)
                except Exception:  # noqa: BLE001
                    pass
            self.update()
            return
        if source.width() < 10 or source.height() < 10:
            return
        self._pix = source.grab()
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        from PyQt5.QtCore import QRectF
        from PyQt5.QtGui import QPainterPath
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setRenderHint(QPainter.SmoothPixmapTransform, True)
        outer = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        clip = QPainterPath()
        clip.addRoundedRect(outer, CARD_RADIUS, CARD_RADIUS)
        p.setClipPath(clip)
        p.fillRect(self.rect(), QColor("#f8fafc"))
        if self._pix is not None and not self._pix.isNull():
            size = self._pix.size().scaled(self.size(), Qt.KeepAspectRatio)
            x, y = (self.width() - size.width()) // 2, (self.height() - size.height()) // 2
            p.drawPixmap(QRect(x, y, size.width(), size.height()), self._pix)
        else:
            p.setPen(QColor("#64748b"))
            p.drawText(self.rect().adjusted(24, 24, -24, -24), Qt.AlignCenter | Qt.TextWordWrap, self.hidden_text)
        p.setClipping(False)
        p.setPen(QColor("#e5e7eb"))
        p.setBrush(Qt.NoBrush)
        p.drawRoundedRect(outer, CARD_RADIUS, CARD_RADIUS)
        p.end()

