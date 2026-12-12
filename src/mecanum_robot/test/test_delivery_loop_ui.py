"""Hộp "Bản đồ" (bỏ chữ "chuẩn hóa") + vòng lặp đi qua các điểm đến đã lưu (2026-12-06)."""
import json
from pathlib import Path


def _window(tmp_path, monkeypatch):
    import rclpy
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.dashboard import Dashboard
    from mecanum_robot.ros_bridge import DashboardRosNode

    monkeypatch.setenv("MECANUM_CAMERA_URL", "http://127.0.0.1:9/stream")
    monkeypatch.setenv("MECANUM_CHILD_GROUPS_FILE", str(tmp_path / "groups"))
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = DashboardRosNode()
    return app, node, Dashboard(node)


def _close(app, node, window):
    import rclpy
    window.mode = "STOP"
    window.stop_background_threads()
    window.deleteLater()
    node.destroy_node()
    rclpy.shutdown()
    app.processEvents()


def test_map_box_renamed_and_loop_controls_present(tmp_path, monkeypatch):
    from PyQt5.QtWidgets import QGroupBox
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        titles = [b.title() for b in w.findChildren(QGroupBox)]
        assert "Bản đồ" in titles
        assert not any("Bản đồ chuẩn hóa" in t for t in titles)
        assert "chuẩn hóa" not in w.normalized_map_status.text()
        assert w.start_delivery_loop_button.isEnabled() and not w.stop_delivery_loop_button.isEnabled()
        assert w.delivery_loop_count.value() == 0                       # 0 = lặp mãi
    finally:
        _close(app, node, w)


def _loop_setup(w, tmp_path, monkeypatch, sent):
    dest = tmp_path / "pts.json"
    dest.write_text(json.dumps([{"x": 0, "y": 0, "label": "A"}, {"x": 1, "y": 0, "label": "B"},
                                {"x": 1, "y": 1, "label": "C"}]))
    monkeypatch.setattr(w, "_launch_alive", lambda role: True)
    monkeypatch.setattr(w, "_has_fresh_nav_scan", lambda: True)
    monkeypatch.setattr(w, "_has_fresh_map_pose", lambda: True)
    monkeypatch.setattr(w, "_destination_file", lambda _m: dest)
    monkeypatch.setattr(w.nav_map_combo, "currentData", lambda: str(tmp_path / "room.yaml"))
    monkeypatch.setattr(w.ros.nav_client, "server_is_ready", lambda: True)
    monkeypatch.setattr(w.ros, "navigate_to", lambda x, y, th, **kw: sent.append(kw.get("label", "")) or True)
    monkeypatch.setattr(w.ros, "cancel_navigation", lambda: sent.append("CANCEL"))
    monkeypatch.setattr(w, "set_mode", lambda m: setattr(w, "mode", m))
    from mecanum_robot.dashboard import QMessageBox, QTimer
    monkeypatch.setattr(QTimer, "singleShot", staticmethod(lambda ms, fn: None))     # bước kế gọi tay
    monkeypatch.setattr(QMessageBox, "question", staticmethod(lambda *a, **k: QMessageBox.Yes))
    w.nav2_action_ready = True
    w.latest_map_pose = (0.0, 0.0, 0.0)
    w.latest_stm_safety_stop = False


def _finish(w, ok=True):
    w._motion_on_nav_finished(4 if ok else 6)
    if w.motion_test_active:
        w._motion_start_next()


def test_loop_visits_each_point_exactly_n_times_and_records(tmp_path, monkeypatch):
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        sent = []
        _loop_setup(w, tmp_path, monkeypatch, sent)
        w.delivery_loop_count.setValue(2)
        w.start_delivery_loop()
        assert w.delivery_loop_active and w.stop_delivery_loop_button.isEnabled()
        assert not w.start_delivery_loop_button.isEnabled()
        _finish(w)                       # A ok
        _finish(w, ok=False)             # B lỗi ⇒ thử lại B
        assert "thử lại B" in w.delivery_loop_status.text()
        w._motion_start_next()           # gọi lặp (timer trùng) không được gửi B lần nữa
        for _ in range(4):               # B, C, A, B
            _finish(w)
        _finish(w)                       # C ⇒ hết kế hoạch
        labels = [s.split()[1] for s in sent if s.startswith("Test")]
        assert labels == ["A", "B", "B", "C", "A", "B", "C"]
        assert not w.motion_test_active and w.start_delivery_loop_button.isEnabled()
        assert w._loop_visit_counts() == {"A": 2, "B": 2, "C": 2}
        assert len(w.motion_test_results) == 7 and sum(not r.success for r in w.motion_test_results) == 1
        assert "mỗi điểm đến đúng 2 lần" in w.delivery_loop_status.text() and "1 lần thử lại" in w.delivery_loop_status.text()
        assert w.motion_detail_table.rowCount() == 7                  # tab Kiểm thử tự ghi
    finally:
        _close(app, node, w)


def test_loop_stops_safely_after_three_failures_at_same_point(tmp_path, monkeypatch):
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        sent = []
        _loop_setup(w, tmp_path, monkeypatch, sent)
        w.delivery_loop_count.setValue(3)
        w.start_delivery_loop()
        for _ in range(3):
            _finish(w, ok=False)
        assert not w.motion_test_active and "không tới được A sau 3 lần thử" in w.delivery_loop_status.text()
    finally:
        _close(app, node, w)


def test_loop_infinite_appends_rounds_and_stop_cancels(tmp_path, monkeypatch):
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        sent = []
        _loop_setup(w, tmp_path, monkeypatch, sent)
        w.delivery_loop_count.setValue(0)                              # ∞
        w.start_delivery_loop()
        for _ in range(7):
            _finish(w)
        assert w.motion_test_active and w._loop_visit_counts() == {"A": 3, "B": 2, "C": 2}
        assert "Vòng 3/∞" in w.delivery_loop_status.text()
        w.stop_delivery_loop()
        assert not w.motion_test_active and sent[-1] == "CANCEL"
    finally:
        _close(app, node, w)


def test_map_shown_and_points_saved_before_nav2(tmp_path, monkeypatch):
    """Chọn bản đồ ở hộp "Bản đồ" ⇒ hiện ngay (AMCL/Nav2 đang tắt), cùng lựa chọn với mục Nav2, lưu điểm được."""
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        maps = tmp_path / "maps"
        maps.mkdir()
        (maps / "room.pgm").write_bytes(b"P5\n20 20\n255\n" + bytes([254] * 400))
        (maps / "room.yaml").write_text("image: room.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n"
                                        "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
        monkeypatch.setattr(w, "_launch_alive", lambda role: False)
        assert w.overview_map_combo.model() is w.map_combo.model()          # cùng một danh sách
        w.map_combo.addItem("room", str((maps / "room.yaml").resolve()))
        w.overview_map_combo.setCurrentIndex(w.overview_map_combo.count() - 1)
        app.processEvents()
        assert w.map_combo.currentIndex() == w.overview_map_combo.currentIndex()   # chọn ở hộp Bản đồ = chọn cho Nav2
        assert not w.route_map_view.isHidden()                              # hiện ngay, chưa cần AMCL/Nav2
        assert "Bật Nav2" in w.normalized_map_status.text()
        w.overview_destination_name.setText("Bàn")
        w.overview_goal_x.setValue(0.4)
        w.overview_goal_y.setValue(0.3)
        monkeypatch.setattr("mecanum_robot.dashboard.QMessageBox.warning", lambda *a, **k: None)
        monkeypatch.setattr("mecanum_robot.dashboard.QMessageBox.information", lambda *a, **k: None)
        w.save_overview_destination()
        saved = json.loads((maps / "room_destinations.json").read_text())
        assert saved and saved[-1]["label"] == "Bàn"
    finally:
        _close(app, node, w)


def test_costmap_view_preview_before_nav2(tmp_path, monkeypatch):
    """Nút Xem costmap: Nav2 tắt ⇒ costmap xem trước từ bản đồ đang chọn; tắt nút ⇒ ẩn."""
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        maps = tmp_path / "maps"
        maps.mkdir()
        pgm = bytearray([254] * 400)
        for i in range(20):
            pgm[10 * 20 + i] = 0                                         # một bức tường giữa map
        (maps / "room.pgm").write_bytes(b"P5\n20 20\n255\n" + bytes(pgm))
        (maps / "room.yaml").write_text("image: room.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n"
                                        "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
        monkeypatch.setattr(w, "_launch_alive", lambda role: False)
        w.map_combo.addItem("room", str((maps / "room.yaml").resolve()))
        w.map_combo.setCurrentIndex(w.map_combo.count() - 1)
        app.processEvents()
        grid = w.route_map_view.global_costmap
        assert grid and grid.get("preview") and grid["width"] == 20
        assert w._cost_level_at(0.5, 0.475) == 100                        # ô tường (hàng 10 tính từ trên ⇒ y ≈ 0.475)
        w.costmap_view_button.setChecked(False)
        app.processEvents()
        assert w.route_map_view.global_costmap is None
    finally:
        _close(app, node, w)


def test_rviz_goal_stops_loop_without_cancelling_new_goal(tmp_path, monkeypatch):
    """ADR-146: goal RViz chen vào ⇒ dừng vòng lặp, không huỷ goal mới, không chờ mãi."""
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        sent = []
        _loop_setup(w, tmp_path, monkeypatch, sent)
        w.delivery_loop_count.setValue(2)
        w.start_delivery_loop()
        assert w.motion_test_active
        w.ros.signals.navigation.emit({"status": "external_goal", "detail": "Goal RViz"})
        app.processEvents()
        assert not w.motion_test_active
        assert "CANCEL" not in sent
        assert "goal khác" in w.delivery_loop_status.text()
    finally:
        _close(app, node, w)


def test_delete_all_destinations_backs_up_and_clears(tmp_path, monkeypatch):
    """ADR-150: nút 'Xóa tất cả điểm đến' — file thành [], có .bak, map/combo trống."""
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        dest = tmp_path / "room_destinations.json"
        original = [{"x": 0, "y": 0, "label": "A"}, {"x": 1, "y": 0, "label": "B"}]
        dest.write_text(json.dumps(original))
        monkeypatch.setattr(w, "_destination_file", lambda _m: dest)
        monkeypatch.setattr(w.nav_map_combo, "currentData", lambda: str(tmp_path / "room.yaml"))
        from mecanum_robot.dashboard import QMessageBox
        monkeypatch.setattr(QMessageBox, "question", staticmethod(lambda *a, **k: QMessageBox.Yes))
        w.load_overview_destinations(str(tmp_path / "room.yaml"))
        assert w.overview_destinations_combo.count() == 3
        assert w.delete_all_destinations_button.text() == "Xóa tất cả điểm đến"
        w.delete_all_overview_destinations()
        assert json.loads(dest.read_text()) == []
        assert json.loads((tmp_path / "room_destinations.json.bak").read_text()) == original
        assert w.overview_destinations_combo.count() == 1
        assert w.route_map_view.named_destinations == []
        assert w.route_map_view.selected_goal is None
    finally:
        _close(app, node, w)


def test_delete_all_destinations_blocked_while_loop_runs(tmp_path, monkeypatch):
    app, node, w = _window(tmp_path, monkeypatch)
    try:
        dest = tmp_path / "room_destinations.json"
        dest.write_text(json.dumps([{"x": 0, "y": 0, "label": "A"}]))
        monkeypatch.setattr(w, "_destination_file", lambda _m: dest)
        monkeypatch.setattr(w.nav_map_combo, "currentData", lambda: str(tmp_path / "room.yaml"))
        from mecanum_robot.dashboard import QMessageBox
        asked = []
        monkeypatch.setattr(QMessageBox, "question",
                            staticmethod(lambda *a, **k: asked.append(1) or QMessageBox.Yes))
        w.motion_test_active = True
        w.delete_all_overview_destinations()
        assert asked == []
        assert json.loads(dest.read_text()) == [{"x": 0, "y": 0, "label": "A"}]
        w.motion_test_active = False
    finally:
        _close(app, node, w)
