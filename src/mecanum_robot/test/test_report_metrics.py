"""Số liệu báo cáo theo mục 5 phiếu giao đề tài + tab "Kiểm thử & Báo cáo"."""
import math
import os

import pytest

from mecanum_robot.motion_test import TestResult
from mecanum_robot.report_metrics import (CommandRecord, LatencyProbe, avoidance_summary, detection_trial_from_scene,
                                          odom_trial_from_poses, stats, summary_rows)


def test_stats_p95_and_empty():
    s = stats(range(1, 101))
    assert s.n == 100 and s.mean == pytest.approx(50.5) and s.p95 == pytest.approx(95.05) and s.max == 100
    assert stats([None, float("nan")]).n == 0


def test_odometry_error_percent_straight_and_turn():
    t = odom_trial_from_poses("thẳng", 1.0, (0, 0, 0), (1.05, 0, 0), (0, 0, 0), (0.98, 0, 0))
    assert t.odom_raw == pytest.approx(1.05) and t.error("raw") == pytest.approx(0.05)
    assert t.error_pct("ekf") == pytest.approx(2.0)
    q = odom_trial_from_poses("quay", 90.0, None, None, (0, 0, 0), (0, 0, math.radians(85)))
    assert q.odom_raw is None and q.odom_ekf == pytest.approx(85.0) and q.error_pct() == pytest.approx(100 * 5 / 90)


def test_avoidance_rate_counts_only_goals_that_met_obstacles():
    rows = [TestResult("A", 1, True, min_clearance_m=1.2),                 # đường trống
            TestResult("A", 2, True, min_clearance_m=0.35),                # gặp vật, né được
            TestResult("B", 1, True, recoveries=1, min_clearance_m=0.8),   # phải recovery, vẫn tới
            TestResult("B", 2, False, collision=True, min_clearance_m=0.15)]
    a = avoidance_summary(rows)
    assert (a.goals, a.with_obstacle, a.avoided, a.collisions) == (4, 3, 2, 1)
    assert a.avoid_rate == pytest.approx(200 / 3) and a.min_clearance_m == 0.15


def test_detection_matches_label_and_distance():
    scene = {"objects": [{"label": "chair", "distance_m": 1.12}, {"label": "person", "distance_m": 2.0}]}
    d = detection_trial_from_scene("Chair", 1.0, scene, 21.0)
    assert d.correct and d.distance_error_m == pytest.approx(0.12)
    miss = detection_trial_from_scene("bottle", 1.0, scene)
    assert not miss.correct and miss.distance_error_m is None


def test_summary_rows_follow_assignment_order():
    probe = LatencyProbe()
    probe.add("LiDAR /scan", 0.08)
    cmds = [CommandRecord("robot tiến 20 cm", "move", "ok", 0.4, True), CommandRecord("dừng", "stop", "ok", 0.1, True),
            CommandRecord("robot quay trái", "move", "ok", 0.5, False), CommandRecord("x", "", "", None, None)]
    rows = summary_rows(probe, stats([1.2]), stats([0.4]), None, [], avoidance_summary([]), [], 3, 4, cmds)
    assert [r[0] for r in rows] == ["1. Độ trễ", "2. Sai số odometry / định vị", "3. Tránh vật cản", "4. Nhận diện",
                                    "5. Tỷ lệ thực thi lệnh đúng"]
    assert "LiDAR /scan TB 80 ms" in rows[0][1] and "goal→chạy TB 1.20 s" in rows[0][1]
    assert rows[3][1] == "chưa đo"
    assert "goal Nav2 75.0 % (3/4)" in rows[4][1] and "lệnh NL/giọng nói 66.7 % (2/3)" in rows[4][1]
    assert cmds[1].is_stop and not cmds[0].is_stop


def test_report_tab_ui_and_export(tmp_path, monkeypatch):
    (tmp_path / "Downloads").mkdir()
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication, QGroupBox
    from mecanum_robot import report_tab
    from mecanum_robot.report_tab import ReportTabMixin
    from PyQt5.QtWidgets import QMainWindow, QWidget, QVBoxLayout

    app = QApplication.instance() or QApplication([])

    class Ros:
        latest_odom_raw_pose = (0.0, 0.0, 0.0)
        latest_odom_pose = (0.0, 0.0, 0.0)
        latency_probe = None
        last_odom_twist = (0.0, 0.0, 0.0)

    class W(ReportTabMixin, QMainWindow):
        def __init__(self):
            super().__init__()
            self.ros = Ros()
            self.motion_test_results = [TestResult("A", 1, True, endpoint_error_m=0.04, x_error_m=0.03,
                                                   y_error_m=0.02, theta_error_deg=2.0, min_clearance_m=0.4,
                                                   response_s=0.9)]
            self.motion_test_points = ()
            page = QWidget(); lay = QVBoxLayout(page)
            lay.addWidget(self.build_report_summary_box())
            for b in self.build_report_detail_boxes():
                lay.addWidget(b)
            self.setCentralWidget(page)

    w = W()
    titles = [b.title() for b in w.findChildren(QGroupBox)]
    for prefix in ("Báo cáo theo phiếu", "1. Độ trễ", "2. Sai số odometry", "3. Tránh vật cản", "4. Nhận diện",
                   "5. Tỷ lệ thực thi lệnh đúng"):
        assert any(t.startswith(prefix) for t in titles), prefix
    # odometry: bắt đầu ⇒ robot đi 1.03 m ⇒ thước 1.00 m
    w.start_odom_trial()
    w.ros.latest_odom_raw_pose = (1.05, 0.0, 0.0); w.ros.latest_odom_pose = (1.03, 0.0, 0.0)
    w.finish_odom_trial(1.0)
    # lệnh NL: request ⇒ reply ⇒ chấm đúng
    w.on_report_ai_request("robot tiến 20 cm")
    w.on_report_ai_reply({"say": "Đã tiến 20 cm", "intent": "move", "latency_s": 0.6})
    w.report_cmd_table.selectRow(0); w.mark_selected_commands(True)
    # nhận diện: không có /scene ⇒ báo, không ghi
    w.record_detection_trial()
    assert not w.report_detections and "./run_robot.sh" in w.report_detect_status.text()
    w.on_report_scene({"objects": [{"label": "chair", "distance_m": 1.05}]})
    w.report_detect_label.setCurrentText("chair"); w.report_detect_distance.setValue(1.0)
    w.record_detection_trial()
    w.refresh_report()
    cells = [w.report_summary_table.item(r, 1).text() for r in range(5)]
    assert "goal→chạy TB 0.90 s" in cells[0] and "AI hỏi→đáp TB 0.60 s" in cells[0]
    assert "odometry sai TB 3.0 %" in cells[1] and "định vị điểm cuối TB 0.040 m" in cells[1]
    assert "né thành công 100.0 % (1/1)" in cells[2]
    assert "nhận đúng 100.0 % (1/1)" in cells[3]
    assert "goal Nav2 100.0 % (1/1)" in cells[4] and "lệnh NL/giọng nói 100.0 % (1/1)" in cells[4]
    out = w.export_report(tmp_path / "r", downloads=tmp_path / "Downloads", open_folder=False)
    assert out.parent == tmp_path / "Downloads" and out.name.startswith("robot_report_")
    assert "Đã lưu vào Downloads" in w.report_status.text()
    assert (tmp_path / "r" / "bao_cao.md").is_file()               # bản gốc vẫn ở ~/robot_reports
    assert (out / "5_lenh.csv").read_bytes().startswith(b"\xef\xbb\xbf")
    md = (out / "bao_cao.md").read_text(encoding="utf-8")
    for h in ("## 1. Độ trễ", "## 2. Sai số odometry / định vị", "## 3. Tránh vật cản", "## 4. Nhận diện",
              "## 5. Tỷ lệ thực thi lệnh đúng", "| 5. Tỷ lệ thực thi lệnh đúng |"):
        assert h in md
    assert sorted(p.name for p in out.glob("*.csv")) == ["1_do_tre.csv", "2a_odometry.csv", "2b_dinh_vi.csv",
                                                         "3_nav2_tung_lan.csv", "4_nhan_dien.csv", "5_lenh.csv"]


def test_dashboard_wires_report_tab():
    from pathlib import Path
    src = (Path(__file__).resolve().parents[1] / "mecanum_robot" / "dashboard.py").read_text(encoding="utf-8")
    assert "class Dashboard(ReportTabMixin, QMainWindow)" in src
    assert "self.build_report_summary_box()" in src and "self.build_report_detail_boxes()" in src
    assert "self.report_sample_nav_response(current)" in src and 'response_s=current.get("response_s")' in src
