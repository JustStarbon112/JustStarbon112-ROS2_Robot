"""Dựng thật DashboardRosNode: lỗi khởi tạo (vd. decorator lệch, 2026-11-18) làm dashboard tắt ngay khi mở app."""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "88"
for key in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "FASTRTPS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)


def test_dashboard_ros_node_constructs_and_voice_level_signal():
    import rclpy
    from PyQt5.QtWidgets import QApplication
    from std_msgs.msg import Float32MultiArray
    from mecanum_robot.ros_bridge import DashboardRosNode
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    try:
        node = DashboardRosNode()
        got = []
        node.signals.ai_voice_level.connect(lambda src, vals: got.append((src, vals)))
        node._on_ai_voice_level(Float32MultiArray(data=[1.0, 0.25, 0.5]))
        assert got == [(1, [0.25, 0.5])]
        node.destroy_node()
    finally:
        rclpy.shutdown()
    app.processEvents()


def test_full_dashboard_window_constructs(tmp_path, monkeypatch):
    """Dựng cả cửa sổ Dashboard (offscreen) — lỗi khởi tạo bất kỳ tab nào làm app tắt ngay khi mở."""
    import rclpy
    from PyQt5.QtWidgets import QApplication
    monkeypatch.setenv("MECANUM_CAMERA_URL", "http://127.0.0.1:9/stream")
    monkeypatch.setenv("MECANUM_CHILD_GROUPS_FILE", str(tmp_path / "groups"))
    from mecanum_robot.dashboard import Dashboard
    from mecanum_robot.ros_bridge import DashboardRosNode
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    try:
        node = DashboardRosNode()
        window = Dashboard(node)
        app.processEvents()
        try:
            _check_dashboard(window, node, app)
        finally:                                  # luôn dừng luồng nền, kể cả khi assert sai (tránh abort QThread)
            window.mode = "STOP"
            window.stop_background_threads()
            window.deleteLater()
            node.destroy_node()
    finally:
        rclpy.shutdown()
    app.processEvents()


def _check_dashboard(window, node, app):
    from PyQt5.QtWidgets import QApplication
    if True:
        assert window.tabs.indexOf(window.ai_tab) >= 0
        assert window.tabs.indexOf(window.motion_test_tab) >= 0
        assert not hasattr(window, "labview_tcp_status")
        assert window.motion_chart is not None
        assert window.ai_mic_button is not None and window.ai_wave is not None
        # ADR-079/080/084 sau ADR-094 Phase 5: tab SLAM & Nav2 đã bỏ.
        # Opt-in giờ nằm ở flag/env, dashboard publish trạng thái lúc init.
        assert not hasattr(window, "slam_voxel_check")
        assert not hasattr(window, "global_voxel_check")
        assert not hasattr(window, "slam_teleop_smooth_check")
        assert window._slam_voxel_enabled() == window._slam_voxel_supported()
        assert window._global_voxel_enabled() == window._global_voxel_supported()
        # ADR-101: tab AI là voice-only — không còn chat/ô nhập/nút gửi.
        assert not hasattr(window, "ai_log")
        assert not hasattr(window, "ai_input")
        assert not hasattr(window, "ai_send_button")
        assert window.ai_voice_big is not None
        assert window.ai_last_heard is not None
        window.set_ai_enabled(True)
        assert window.ai_enabled
        window.on_ai_reply({"status": "ready", "say": "sẵn sàng"})
        # ADR-043: chỉ nút của chế độ đang chạy mang màu nhấn
        window._highlight_mode("NAV")
        assert window.mode_buttons["NAV"].property("role") == "primary"
        assert all(b.property("role") == "secondary" for k, b in window.mode_buttons.items() if k != "NAV")
        window._highlight_mode("STOP")
        assert all(b.property("role") == "secondary" for b in window.mode_buttons.values())



def test_dashboard_resubscribes_status_after_silence(monkeypatch):
    """2026-11-19: Discovery Server khởi động lại khi tunnel rớt ⇒ dashboard không khớp lại, ESP32/STM32 OFFLINE mãi.
    Im lặng > 8 s ⇒ tạo lại subscription trạng thái (cooldown 15 s); có bản tin ⇒ không đụng."""
    import time
    import rclpy
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.ros_bridge import DashboardRosNode
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    try:
        node = DashboardRosNode()
        now = time.monotonic()
        node.status_node_started = node.last_status_resubscribe = now - 20.0
        node.pi_hardware_time = now - 1.0                       # còn tươi ⇒ không tạo lại
        assert not node.status_resubscribe_due(now)
        node.pi_hardware_time = now - 9.0                       # im lặng 9 s
        assert node.status_resubscribe_due(now)
        before = list(node.status_subscriptions)
        node.check_status_streams()
        assert node.status_resubscribe_count == 1 and len(node.status_subscriptions) == 6
        assert all(a is not b for a, b in zip(before, node.status_subscriptions))
        topics = {s.topic_name for s in node.subscriptions}
        assert {"/robot/gateway/status", "/robot/hardware/status", "/robot/bridge/esp32/rx"} <= topics
        assert sum(s.topic_name == "/robot/hardware/status" for s in node.subscriptions) == 1   # không nhân đôi
        node.check_status_streams()                             # trong cooldown ⇒ không tạo lại lần nữa
        assert node.status_resubscribe_count == 1
        node.destroy_node()
    finally:
        rclpy.shutdown()
    app.processEvents()


def test_yolo_view_draws_lidar_dots_offscreen():
    """Tab AI: chấm LiDAR + nhãn khoảng cách vẽ được trên khung YOLO (letterbox), chip có 'LiDAR'."""
    from PyQt5.QtGui import QImage, QColor
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.ui_widgets import YoloView, lidar_dot_color, pipeline_steps
    app = QApplication.instance() or QApplication([])
    view = YoloView()
    view.resize(420, 420)
    img = QImage(640, 640, QImage.Format_RGB888)
    img.fill(QColor("#334155"))
    view._image = img
    scene = {"yolo_input": [640, 1.0, [0, 80]], "objects": [], "summary": "x",
             "lidar": {"count": 2, "points": [[100, 300, 0.4], [320, 300, 0.82]],
                       "nearest": {"d": 0.4, "u": 100, "v": 300, "side": "trái"}, "thirds": {}}}
    view.setScene(scene)
    view.repaint()
    app.processEvents()
    assert any("LiDAR 2 điểm" in s for s in pipeline_steps({}, scene))
    assert lidar_dot_color(0.4) == "#ef4444" and lidar_dot_color(2.0) == "#22c55e"


def test_yolo_caption_uses_lidar_when_yolo_names_nothing():
    from mecanum_robot.ui_widgets import caption_text
    scene = {"summary": "Phía trước không nhận ra vật nào.", "objects": [],
             "lidar": {"count": 3, "nearest": {"d": 0.82, "u": 1, "v": 1, "side": "giữa"}}}
    assert "0.82 m" in caption_text(scene) and "không nhận ra" not in caption_text(scene)
    assert caption_text({"summary": "Có ghế.", "objects": [{"label": "chair"}], "lidar": scene["lidar"]}) == "Có ghế."


def test_start_pose_store_per_map_adr042(tmp_path):
    from mecanum_robot import start_pose_store as s
    f = tmp_path / "start.json"
    assert s.load("room", f) is None
    assert s.save("/maps/room_normalized.yaml", 1.25, -0.5, 1.57, "2D Pose Estimate (RViz)", f)
    got = s.load("room.yaml", f)                      # cùng map dù nạp bản chuẩn hoá
    assert got["x"] == 1.25 and got["y"] == -0.5 and got["source"].startswith("2D Pose")
    assert s.load("other", f) is None
    f.write_text("{hỏng")
    assert s.load("room", f) is None and not s.save("", 0, 0, 0, path=f)
