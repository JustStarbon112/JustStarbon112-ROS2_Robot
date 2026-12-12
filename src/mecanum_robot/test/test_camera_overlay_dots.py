"""Chấm LiDAR vẽ chồng lên khung camera mới (không hiển thị ảnh overlay 5 Hz cũ ⇒ hết nhấp nháy)."""
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from mecanum_robot.camera_lidar_fusion import FusionPoint, overlay_dots


def test_overlay_dots_colors_match_distance_scale():
    dots = overlay_dots([FusionPoint(10, 20, 0.2), FusionPoint(30, 40, 4.0)], 0.2, 4.0)
    assert dots[0] == (10.0, 20.0, (255, 0, 32))
    assert dots[1] == (30.0, 40.0, (0, 255, 32))


def test_camera_view_paints_dots_on_new_frames_and_expires():
    from PyQt5.QtGui import QColor, QImage
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.ui_widgets import CameraView
    app = QApplication.instance() or QApplication([])
    view = CameraView()
    view.resize(640, 480)
    frame = QImage(640, 480, QImage.Format_RGB888)
    frame.fill(QColor(0, 0, 0))
    view.setImage(frame)
    view.setOverlayPoints([(320.0, 240.0, (255, 0, 32))], (640, 480))
    assert view.overlay_points_active()
    shot = view.grab().toImage()
    assert QColor(shot.pixel(320, 240)).red() > 200
    new_frame = QImage(640, 480, QImage.Format_RGB888)      # khung mới: chấm vẫn còn (không phải ảnh overlay cũ)
    new_frame.fill(QColor(0, 0, 80))
    view.setImage(new_frame)
    shot = view.grab().toImage()
    assert QColor(shot.pixel(320, 240)).red() > 200 and QColor(shot.pixel(10, 10)).blue() > 60
    view._dots_mono = time.monotonic() - 5.0                 # LiDAR ngừng ⇒ chấm cũ tự ẩn
    assert not view.overlay_points_active()
    view.setOverlayPoints([])
    assert not view.overlay_points_active()
    app.processEvents()
