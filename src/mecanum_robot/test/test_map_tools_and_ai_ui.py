"""ADR-031: công cụ như RViz trên bản đồ chuẩn hoá, một chủ goal (RViz không gửi /goal_pose trùng), AI tab, bỏ tuyến lặp."""
import math
import os
from pathlib import Path

import pytest
import yaml

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
PKG = Path(__file__).resolve().parents[1]


def test_relative_goal_math():
    from mecanum_robot.nav_goal_math import body_offset_to_relative, drag_yaw, progress_text, relative_goal
    d, b = body_offset_to_relative(0.0, 0.2)                     # sang trái 20 cm
    gx, gy, gyaw = relative_goal(1.0, 1.0, math.pi / 2, d, b)    # robot quay mặt +y ⇒ trái = −x
    assert (gx, gy) == pytest.approx((0.8, 1.0)) and gyaw == pytest.approx(math.pi / 2)
    _x, _y, yaw = relative_goal(0, 0, 3.0, 0.0, 0.0, math.radians(90))
    assert -math.pi <= yaw <= math.pi
    assert drag_yaw(0, 0, 0, 1) == pytest.approx(math.pi / 2) and drag_yaw(0, 0, 0.01, 0, default=0.7) == 0.7
    assert progress_text({"distance_remaining": 2.345, "eta_s": 12.0, "recoveries": 1}) == \
        "Nav2: đang tới đích · còn 2.35 m · ~12 s · hồi phục 1 lần"


def test_rviz_2d_goal_pose_no_longer_double_sends():
    for name in ("mecanum_nav2.rviz", "mecanum_mapping.rviz", "mecanum_robot_3d.rviz"):
        tools = yaml.safe_load((PKG / "rviz" / name).read_text())["Visualization Manager"]["Tools"]
        set_goal = [t for t in tools if t["Class"] == "rviz_default_plugins/SetGoal"][0]
        assert set_goal["Topic"]["Value"] == "/robot/rviz_goal_pose", name      # bt_navigator không nghe topic này
    src = (PKG / "mecanum_robot" / "ros_bridge.py").read_text()
    assert '"/robot/rviz_goal_pose", self.on_goal_pose' in src and '"/goal_pose", self.on_goal_pose' not in src


def test_route_map_view_drag_tool_emits_pose_and_heading():
    from PyQt5.QtCore import QEvent, QPoint, Qt
    from PyQt5.QtGui import QImage, QMouseEvent
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.dashboard_map.map_view import RouteMapView
    app = QApplication.instance() or QApplication([])
    view = RouteMapView()
    view.resize(400, 400)
    img = QImage(200, 200, QImage.Format_Grayscale8)
    img.fill(254)
    view.map_image = img
    view.resolution, view.origin = 0.05, (0.0, 0.0, 0.0)
    got = []
    view.pose_tool_finished.connect(lambda *a: got.append(a))
    view.pose_tool = "goal2d"

    def ev(kind, x, y):
        return QMouseEvent(kind, QPoint(x, y), Qt.LeftButton, Qt.LeftButton, Qt.NoModifier)
    view.mousePressEvent(ev(QEvent.MouseButtonPress, 200, 200))
    view.mouseMoveEvent(ev(QEvent.MouseMove, 200, 120))          # kéo LÊN màn hình = +y bản đồ
    view.mouseReleaseEvent(ev(QEvent.MouseButtonRelease, 200, 120))
    assert got and got[0][0] == "goal2d"
    assert got[0][3] == pytest.approx(math.pi / 2, abs=0.05)
    assert view.selected_goal is not None and view.goal_yaw == pytest.approx(math.pi / 2, abs=0.05)
    app.processEvents()


def test_external_rviz_goal_claims_nav_mode():
    from types import SimpleNamespace
    from mecanum_robot.dashboard import Dashboard

    class Dummy:
        mode = "STOP"
        nav_status = SimpleNamespace()
        nav_progress_label = SimpleNamespace(setText=lambda _text: None)

        def __init__(self):
            self.modes = []

        def set_mode(self, mode):
            self.modes.append(mode)
            self.mode = mode

        def _set_status_label(self, *_args):
            pass

    dummy = Dummy()
    Dashboard.update_navigation(dummy, {"status": "sending", "x": 0.0, "y": 0.0})
    assert dummy.modes == ["NAV"] and dummy.mode == "NAV"
    Dashboard.update_navigation(dummy, {"status": "accepted"})
    assert dummy.modes == ["NAV"]


def test_overview_has_rviz_tools_free_labels_and_no_loop_ui():
    src = (PKG / "mecanum_robot" / "dashboard.py").read_text()
    for key in ('("initial", "⊕ 2D Pose Estimate"', '("goal2d", "➤ 2D Goal Pose"', '("nav2", "⚑ Nav2 Goal"',
                '("mark", "✎ Đánh dấu điểm"'):
        assert key in src
    assert 'QPushButton("BẮT ĐẦU TUYẾN LẶP")' not in src and 'QLabel("Số vòng qua các điểm đã lưu' not in src
    assert "Station A / Station B / Station C" not in src
    assert 'elif kind == "relative":' in src and "self.ros.navigate_relative(" in src


def test_chat_view_limits_messages():
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.ui_widgets import ChatView
    app = QApplication.instance() or QApplication([])
    chat = ChatView(max_messages=5)
    for i in range(12):
        chat.add("user" if i % 2 else "ai", f"tin {i} <b>x</b>")
    chat.appendPlainText("— AI bật —")
    assert len(chat.rows) == 5
    app.processEvents()


def test_modern_ai_widgets_mic_toggle_waveform_typing():
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.ui_widgets import ChatView, MicButton, ToggleSwitch, WaveformView
    app = QApplication.instance() or QApplication([])
    mic = MicButton()
    seen = []
    mic.toggled.connect(seen.append)
    mic.setChecked(True)
    mic.setChecked(True)                       # không phát lại khi không đổi
    mic.setChecked(False)
    assert seen == [True, False]
    wave = WaveformView(bars=10)
    wave.push(1, [0.5, 0.9, 0.7])
    assert wave.source == 1 and wave.active() and list(wave.bars)[-3:] == [0.5, 0.9, 0.7]
    sw = ToggleSwitch("Đọc trả lời")
    sw.setChecked(True)
    assert sw.isChecked()
    chat = ChatView()
    assert not chat.greeting.isHidden() or not chat.isVisible()
    chat.add("user", "xin chào")
    assert chat.greeting.isHidden()
    chat.show_typing(True)
    assert chat.typing()
    chat.add("ai", "chào bạn")
    assert chat.column.indexOf(chat.typing_row) == chat.column.count() - 1   # tin mới luôn nằm trên chỉ báo
    chat.show_typing(False)
    assert not chat.typing()
    app.processEvents()


def test_motion_test_has_global_loop_and_amcl_map_visibility():
    src = (PKG / "mecanum_robot" / "dashboard.py").read_text()
    assert "BẮT ĐẦU VÒNG LẶP" not in src and "BẮT ĐẦU KIỂM THỬ" not in src   # chạy từ ▶ Chạy vòng lặp (tab Điều khiển)
    assert "def start_delivery_loop" in src and "self._start_motion_test(test_points" in src
    assert "self.load_overview_map(selected_map_path)" in src
    assert "self.load_overview_destinations(selected_map_path)" in src
    assert "self.route_map_view.show()" in src
