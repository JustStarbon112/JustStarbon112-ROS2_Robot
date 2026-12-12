"""ADR-093/098: SAS UI và luồng Save → chọn map AMCL/Nav2."""
import os
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "88"
for key in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "FASTRTPS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)


def _write_map_pair(root: Path):
    child = root / "saved_pre_nav_20261203"
    child.mkdir(parents=True)
    yaml_path = child / "map.yaml"
    yaml_path.write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n",
        encoding="utf-8",
    )
    (child / "map.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    return yaml_path


def test_sas_editor_button_has_real_height_in_navigation_tab(tmp_path, monkeypatch):
    import rclpy
    from PyQt5.QtCore import Qt
    from PyQt5.QtWidgets import QApplication, QGroupBox, QPushButton, QScrollArea
    from mecanum_robot.dashboard import Dashboard
    from mecanum_robot.ros_bridge import DashboardRosNode

    monkeypatch.setenv("MECANUM_CAMERA_URL", "http://127.0.0.1:9/stream")
    monkeypatch.setenv("MECANUM_CHILD_GROUPS_FILE", str(tmp_path / "groups"))
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = DashboardRosNode()
    window = Dashboard(node)
    try:
        window.resize(1920, 1080)
        window.show()
        window.tabs.setCurrentWidget(window.nav_tab)
        app.processEvents()

        assert window.sas_status.isVisible()
        buttons = [
            button for button in window.nav_tab.findChildren(QPushButton)
            if button.text() == "Mở SAS với map này"
        ]
        assert len(buttons) == 1
        button = buttons[0]
        assert button.isVisible()
        # Trước hotfix: button.height()==0, sas_group.height()==25.
        assert button.height() >= 24, f"nút SAS bị ép: height={button.height()}"
        assert button.width() >= 100

        groups = [
            group for group in window.nav_tab.findChildren(QGroupBox)
            if group.title().startswith("SAS Map Editor")
        ]
        assert len(groups) == 1
        assert groups[0].height() >= 80, f"nhóm SAS bị ép: height={groups[0].height()}"

        scrolls = [
            area for area in window.nav_tab.findChildren(QScrollArea)
            if area.objectName() == "sas_nav_left_scroll"
        ]
        assert len(scrolls) == 1
        assert scrolls[0].widgetResizable() is True
        assert scrolls[0].horizontalScrollBarPolicy() == Qt.ScrollBarAlwaysOff

        # ADR-094 Phase 5: tab SLAM & Nav2 đã bỏ; map SAS chọn từ danh sách ~/maps.
        tab_texts = [window.tabs.tabText(i) for i in range(window.tabs.count())]
        assert "SLAM && Nav2" not in tab_texts
        assert window.sas_map_combo is not None
        labels = [button.text() for button in window.nav_tab.findChildren(QPushButton)]
        assert "Chọn làm AMCL/Nav2" not in labels
        # ADR-140: không còn nút AMCL riêng; Nav2 tự bật/tắt AMCL; ô chọn bản đồ nằm trong mục Nav2.
        assert "Bật AMCL (nạp bản đồ)" not in labels and "Tắt AMCL" not in labels
        assert "Bật Nav2 (tự bật AMCL)" in labels and "Tắt Nav2 + AMCL" in labels
        assert window.amcl_map_combo is window.nav_map_combo
        assert "Nhập map đã chỉnh sửa (.yaml)" not in labels
    finally:
        window.mode = "STOP"
        window.stop_background_threads()
        window.deleteLater()
        node.destroy_node()
        rclpy.shutdown()
        app.processEvents()


def test_sas_saved_map_is_selected_exact_when_amcl_nav_off(tmp_path, monkeypatch):
    import rclpy
    from PyQt5.QtWidgets import QApplication
    from mecanum_robot.dashboard import Dashboard
    from mecanum_robot.ros_bridge import DashboardRosNode

    monkeypatch.setenv("MECANUM_CAMERA_URL", "http://127.0.0.1:9/stream")
    monkeypatch.setenv("MECANUM_CHILD_GROUPS_FILE", str(tmp_path / "groups"))
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = DashboardRosNode()
    window = Dashboard(node)
    try:
        maps = tmp_path / "maps"
        maps.mkdir()
        map_yaml = _write_map_pair(maps)
        monkeypatch.setattr(window, "_map_directory", lambda: maps)
        monkeypatch.setattr(window, "_launch_alive", lambda _role: False)
        calls = []
        monkeypatch.setattr(
            window, "refresh_saved_maps",
            lambda path, **kwargs: calls.append((Path(path).resolve(), kwargs)),
        )
        monkeypatch.setattr(window, "_confirm_sas_run", lambda _path, _active: False)   # ADR-139: "Chỉ lưu"
        window._on_sas_map_saved(str(map_yaml))
        assert calls == [(map_yaml.resolve(), {"exact": True})]
        assert "đã lưu & chọn map mới" in window.sas_status.text().lower()
    finally:
        window.mode = "STOP"
        window.stop_background_threads()
        window.deleteLater()
        node.destroy_node()
        rclpy.shutdown()
        app.processEvents()


def test_sas_reload_stops_nav2_amcl_then_restarts_amcl_only():
    from mecanum_robot.dashboard import Dashboard

    class _Status:
        def __init__(self):
            self.messages = []

        def showMessage(self, text, _timeout=0):
            self.messages.append(text)

    class _Dummy:
        def __init__(self):
            self.events = []
            self.status = _Status()

        def _launch_alive(self, role):
            return role in ("localization", "navigation")

        def set_mode(self, mode):
            self.events.append(("mode", mode))

        def stop_nav2(self):
            self.events.append(("stop_nav2",))

        def stop_amcl(self):
            self.events.append(("stop_amcl",))

        def refresh_saved_maps(self, path, **kwargs):
            self.events.append(("select", Path(path).resolve(), kwargs))

        def _publish_saved_map(self, path):
            self.events.append(("publish", Path(path).resolve()))
            return True

        def _set_sas_status(self, text):
            self.events.append(("sas_status", text))

        def start_amcl(self):
            self.events.append(("start_amcl",))

        def statusBar(self):
            return self.status

    path = Path("/tmp/maps/saved_pre_nav_20261203/map.yaml")
    dummy = _Dummy()
    Dashboard._apply_sas_map_reload(dummy, path)
    assert dummy.events[:3] == [
        ("mode", "STOP"), ("stop_nav2",), ("stop_amcl",),
    ]
    assert dummy.events[3] == ("publish", path)
    assert dummy.events[4][0] == "select"
    assert dummy.events[4][1] == path
    assert dummy.events[4][2] == {"exact": True}
    assert dummy.events[-1] == ("start_amcl",)
    assert "Nav2" in dummy.status.messages[-1]


def test_adr139_save_and_send_reloads_then_calls_start_nav2(monkeypatch):
    """ADR-139/140: "Bật AMCL + Nav2" ⇒ STOP, dừng AMCL/Nav2 cũ (nạp lại nội dung map mới), chọn map, rồi start_nav2 (tự bật AMCL)."""
    from mecanum_robot.dashboard import Dashboard

    class _Status:
        def showMessage(self, *_a, **_k):
            pass

    class _Dummy:
        def __init__(self):
            self.events = []

        def _launch_alive(self, role):
            return role == "localization"

        def set_mode(self, mode):
            self.events.append(("mode", mode))

        def stop_nav2(self):
            self.events.append(("stop_nav2",))

        def stop_amcl(self):
            self.events.append(("stop_amcl",))

        def refresh_saved_maps(self, path, **kwargs):
            self.events.append(("select", Path(path).resolve()))

        def _publish_saved_map(self, path):
            self.events.append(("publish",))
            return True

        def _set_sas_status(self, text):
            pass

        def start_nav2(self):
            self.events.append(("start_nav2",))

        def statusBar(self):
            return _Status()

    path = Path("/tmp/maps/map3_map_normalized_4x_edited/map.yaml")
    d = _Dummy()
    Dashboard._apply_sas_map_reload(d, path, start_nav=True)
    assert d.events == [("mode", "STOP"), ("stop_amcl",), ("publish",), ("select", path.resolve()), ("start_nav2",)]


def _nav_dummy(tmp_path, *, amcl_alive=False, amcl_map=None, scan=True):
    from mecanum_robot.dashboard import Dashboard

    map_yaml = tmp_path / "room.yaml"
    map_yaml.write_text("image: room.pgm\n")

    class _Combo:
        def currentData(self):
            return str(map_yaml)

    class _Status:
        def showMessage(self, *_a, **_k):
            pass

    class _Timer:
        def start(self, _ms):
            pass

    class _D:
        free_drive_mode = False
        mode = "STOP"
        nav_status = None

        def __init__(self):
            self.events, self.alive = [], {"localization"} if amcl_alive else set()
            self.localization_map, self.scan, self.nav_map_combo = amcl_map, scan, _Combo()
            self._nav_health_timer = _Timer()

        def _launch_alive(self, role):
            return role in self.alive

        def start_amcl(self):
            self.events.append(("start_amcl",))
            self.alive.add("localization")
            self.localization_map = str(map_yaml.resolve())

        def _has_fresh_nav_scan(self):
            return self.scan

        def _set_status_label(self, *_a):
            pass

        def statusBar(self):
            return _Status()

        def _nav_scan_diagnostic(self):
            return "diag"

        def set_mode(self, mode):
            self.events.append(("mode", mode))
            self.mode = mode

        def _has_fresh_map_pose(self):
            return True

        def _start_launch(self, role, launch, *a):
            self.events.append(("launch", role))
            self.alive.add(role)

        def _check_navigation_health(self):
            pass

        def _reset_navigation_health_tracking(self):
            pass

        def _refresh_normalized_map_visibility(self):
            pass

        start_nav2 = Dashboard.start_nav2
        _nav2_after_amcl_ready = Dashboard._nav2_after_amcl_ready

    d = _D()
    d.nav2_pose_wait_deadline = None
    d.ros = type("R", (), {"resend_latest_initial_pose": lambda self: False})()
    return d, map_yaml


def test_adr140_start_nav2_auto_starts_amcl_then_navigation(tmp_path, monkeypatch):
    from mecanum_robot import dashboard as dash
    timers = []
    monkeypatch.setattr(dash.QTimer, "singleShot", staticmethod(lambda ms, fn: timers.append((ms, fn))))
    d, _ = _nav_dummy(tmp_path, scan=False)
    d.start_nav2()
    assert d.events == [("start_amcl",)]                        # chưa khởi Nav2, đang chờ AMCL
    d.scan = True
    timers.pop(0)[1]()                                           # AMCL sẵn sàng ⇒ tiếp tục start_nav2
    assert ("launch", "navigation") in d.events


def test_adr140_start_nav2_reloads_amcl_when_map_differs(tmp_path, monkeypatch):
    from mecanum_robot import dashboard as dash
    monkeypatch.setattr(dash.QTimer, "singleShot", staticmethod(lambda ms, fn: None))
    d, _ = _nav_dummy(tmp_path, amcl_alive=True, amcl_map="/tmp/other.yaml")
    d.start_nav2()
    assert d.events == [("start_amcl",)]                        # đổi map ⇒ nạp lại AMCL trước


def test_adr140_stop_nav2_also_stops_amcl():
    from mecanum_robot.dashboard import Dashboard

    class _D:
        mode = "NAV"
        motion_test_active = False
        delivery_loop_active = False

        def __init__(self):
            self.events = []

        def set_mode(self, mode):
            self.events.append(("mode", mode))

        def _stop_nav2_process(self):
            self.events.append(("stop_nav2_process",))

        def _launch_alive(self, role):
            return role == "localization"

        def stop_amcl(self):
            self.events.append(("stop_amcl",))

    d = _D()
    Dashboard.stop_nav2(d)
    assert d.events == [("mode", "STOP"), ("stop_amcl",)]
