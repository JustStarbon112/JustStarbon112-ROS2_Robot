"""ADR-021: theme không dùng stylesheet toàn app, camera không relayout, costmap vẽ bằng ảnh cache."""
import math
import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PyQt5.QtWidgets")
from PyQt5.QtCore import QPointF, QSize  # noqa: E402
from PyQt5.QtGui import QColor, QImage, QPalette  # noqa: E402

from mecanum_robot import ui_theme  # noqa: E402
from mecanum_robot.ui_widgets import CameraView, UiLagProbe  # noqa: E402


@pytest.fixture(scope="module")
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_apply_theme_uses_palette_not_global_stylesheet(app):
    ui_theme.apply_theme(app)
    assert app.styleSheet() == ""
    assert app.palette().color(QPalette.Window) == QColor(ui_theme.BG)
    assert app.palette().color(QPalette.Highlight) == QColor(ui_theme.ACCENT)


def test_set_role_enterprise_one_accent_adr043(app):
    """ADR-043: chỉ primary tô màu nhấn; danger = chữ đỏ nền trắng; success/warning/mode = nút phụ trắng; QSS chỉ trên từng nút."""
    button = QtWidgets.QPushButton("x")
    ui_theme.set_role(button, "danger")
    assert button.palette().color(QPalette.ButtonText) == QColor(ui_theme.ALARM)
    assert "background:white" in button.styleSheet() and button.font().bold()
    primary = QtWidgets.QPushButton("p")
    ui_theme.set_role(primary, "primary")
    assert ui_theme.ACCENT in primary.styleSheet()
    for role in ("success", "warning", "mode"):
        b = QtWidgets.QPushButton(role)
        ui_theme.set_role(b, role)
        assert b.styleSheet() == ui_theme.SECONDARY_QSS
    neutral = QtWidgets.QPushButton("n")
    ui_theme.set_role(primary, "neutral")
    assert primary.styleSheet() == ""
    assert app.styleSheet() == ""
    estop = QtWidgets.QPushButton("stop")
    ui_theme.set_role(estop, "estop")
    assert estop.minimumHeight() >= 56


def test_hint_and_top_bar_without_stylesheet(app):
    label = QtWidgets.QLabel("hint")
    ui_theme.hint(label)
    assert label.styleSheet() == ""
    assert label.palette().color(QPalette.WindowText) == QColor(ui_theme.MUTED)
    bar, title, sub = QtWidgets.QFrame(), QtWidgets.QLabel("T"), QtWidgets.QLabel("S")
    ui_theme.style_top_bar(bar, title, sub)
    assert bar.autoFillBackground() and title.font().pointSize() == 12


def test_camera_view_new_frame_keeps_size_hint(app):
    view = CameraView("Đang kết nối camera…")
    view.resize(800, 400)
    hint_before = view.sizeHint()
    image = QImage(640, 480, QImage.Format_RGB888)
    image.fill(QColor("#336699"))
    view.setImage(image)
    assert view.sizeHint() == hint_before == QSize(640, 480)
    assert view.has_image() and view.text() == ""
    rect = view.image_rect()  # giữ tỉ lệ 4:3, căn giữa trong 800×400
    assert (rect.width(), rect.height()) == (533, 400) and rect.x() == (800 - 533) // 2
    shot = view.grab().toImage()
    assert shot.pixelColor(400, 200) == QColor("#336699")
    assert shot.pixelColor(5, 200) == CameraView.BACKGROUND
    view.setText("mất kết nối")
    assert not view.has_image() and view.text() == "mất kết nối"


def test_ui_lag_probe_summary():
    lines = []
    probe = UiLagProbe(period_ms=50, sink=lines.append)
    probe.samples = [1.0, 2.0, 3.0, 40.0]
    line = probe.summary_line()
    assert line.startswith("[ui-lag] n=4") and "max=40.0 ms" in line
    assert UiLagProbe.enabled() is (os.environ.get("MECANUM_UI_PROFILE") == "1")


def test_costmap_image_matches_per_cell_geometry(app):
    dashboard = pytest.importorskip("mecanum_robot.dashboard")
    view = dashboard.RouteMapView()
    view.resize(400, 300)
    view.map_image = QImage(80, 60, QImage.Format_RGB32)
    view.origin, view.resolution = (-1.0, -0.5, 0.0), 0.05
    width, height = 10, 6
    data = [0] * (width * height)
    data[2 * width + 3] = 100          # ô (gx=3, gy=2) — hàng tính từ dưới lên
    data[0] = 50
    grid = {"frame_id": "map", "width": width, "height": height, "resolution": 0.1,
            "origin": (-0.5, 0.2, math.radians(30)), "data": tuple(data)}
    image = view._costmap_image(grid)
    assert image is view._costmap_image(grid)  # cache theo đối tượng data
    # hàng 0 của ảnh là phía TRÊN ⇒ ô gy=2 nằm ở hàng ảnh height-1-2
    assert image.pixelColor(3, height - 1 - 2) == view._cost_color(100)
    assert image.pixelColor(0, height - 1) == view._cost_color(50)
    assert image.pixelColor(5, 0).alpha() == 0
    # transform ảnh→canvas phải khớp hình học từng ô cũ: tâm ô (3,2) qua _canvas_point
    ox, oy, yaw = grid["origin"]
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = 3.5 * 0.1, 2.5 * 0.1
    expected = view._canvas_point(ox + c * lx - s * ly, oy + s * lx + c * ly)
    top = height * 0.1

    def canvas(px, py):
        return view._canvas_point(ox + c * px - s * py, oy + s * px + c * py)

    p0, p1, p2 = canvas(0, top), canvas(width * 0.1, top), canvas(0, 0)
    u, v = 3.5, height - 2.5  # tâm pixel ảnh của ô đó
    got = QPointF(p0.x() + u * (p1.x() - p0.x()) / width + v * (p2.x() - p0.x()) / height,
                  p0.y() + u * (p1.y() - p0.y()) / width + v * (p2.y() - p0.y()) / height)
    assert abs(got.x() - expected.x()) < 1e-6 and abs(got.y() - expected.y()) < 1e-6
    view.global_costmap = grid
    view.grab()  # paintEvent chạy được với transform


def test_status_kind_maps_old_colours_adr043():
    assert ui_theme.status_kind("#1b5e20") == "ok"
    assert ui_theme.status_kind("#5d1f1f") == "idle"          # "đang tắt" không còn đỏ sẫm
    assert ui_theme.status_kind("#8b0000") == "alarm"
    assert ui_theme.status_kind("#e65100") == "warn"
    assert ui_theme.status_kind("#4a148c") == "info"
    qss = ui_theme.status_qss("ok")
    assert "#e8f5ee" in qss and ui_theme.OK in qss and "color:white" not in qss
