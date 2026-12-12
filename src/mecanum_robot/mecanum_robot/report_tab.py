"""Tab "Kiểm thử & Báo cáo": số liệu theo mục 5 phiếu giao đề tài (độ trễ · sai số odometry/định vị · tránh vật cản ·
nhận diện · tỷ lệ thực thi lệnh đúng). Mixin cho ``Dashboard`` — chỉ đọc topic, không gửi lệnh nào cho robot.
"""
from __future__ import annotations

import datetime as _dt
import math
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Optional

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (QAbstractItemView, QComboBox, QDoubleSpinBox, QGroupBox, QHBoxLayout, QHeaderView,
                             QInputDialog, QLabel, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout)

from .motion_test import summarize_results
from .report_metrics import (CommandRecord, LatencyProbe, avoidance_summary, csv_text, detection_trial_from_scene,
                             fmt, markdown_table, odom_trial_from_poses, rate, stats, summary_rows)
from .ui_theme import set_role

LATENCY_PROBE_S = 30.0
PI_TUNNEL_IP = "10.200.0.2"
NAV_MOVE_SPEED = 0.03            # m/s hoặc rad/s ⇒ robot "bắt đầu chuyển động" sau khi gửi goal
SCENE_FRESH_S = 3.0
REPORT_DIR = Path.home() / "robot_reports"
DETECT_LABELS = ("person", "chair", "bottle", "cup", "backpack", "laptop", "potted plant", "dining table", "couch",
                 "tv", "book", "suitcase")


def _table(headers, min_h=120) -> QTableWidget:
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(list(headers))
    t.verticalHeader().setVisible(False)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.setMinimumHeight(min_h)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
    t.horizontalHeader().setStretchLastSection(True)
    return t


def _fill(table: QTableWidget, rows) -> None:
    rows = list(rows)
    table.setRowCount(len(rows))
    for r, row in enumerate(rows):
        for c, value in enumerate(row):
            table.setItem(r, c, QTableWidgetItem(str(value)))


class ReportTabMixin:
    @staticmethod
    def _wrap_label(text: str) -> QLabel:
        label = QLabel(text)
        label.setWordWrap(True)
        label.setStyleSheet("color:#607d8b")
        return label

    # ------------------------------------------------------------------ dựng UI
    def _report_init_state(self) -> None:
        self.report_latency = LatencyProbe()
        self.report_latency_running = False
        self.report_odom_trials = []
        self.report_odom_start = None
        self.report_detections = []
        self.report_commands: list[CommandRecord] = []
        self._report_last_scene = None
        self._report_last_scene_t = 0.0
        self._report_last_model_ms = None

    def build_report_summary_box(self) -> QGroupBox:
        """Bảng 5 chỉ tiêu đúng thứ tự mục 5 phiếu giao đề tài + nút đo độ trễ / xuất báo cáo."""
        self._report_init_state()
        box = QGroupBox("Báo cáo theo phiếu giao đề tài — mục 5")
        lay = QVBoxLayout(box)
        self.report_summary_table = _table(("Chỉ tiêu", "Số liệu đo", "Số mẫu"), 170)
        self.report_summary_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.report_summary_table.horizontalHeader().setStretchLastSection(False)
        lay.addWidget(self.report_summary_table)
        row = QHBoxLayout()
        self.report_latency_button = QPushButton(f"Đo độ trễ ({LATENCY_PROBE_S:.0f} s)")
        set_role(self.report_latency_button, "primary")
        self.report_latency_button.setToolTip("Robot đứng yên. Đo tuổi dữ liệu LiDAR/IMU khi tới laptop và ping tunnel Pi.")
        self.report_latency_button.clicked.connect(self.start_latency_probe)
        self.report_export_button = QPushButton("Xuất báo cáo → Downloads (MD + CSV)")
        set_role(self.report_export_button, "secondary")
        self.report_export_button.clicked.connect(self.export_report)
        self.report_status = QLabel("Chạy từng phần bên dưới; bảng tự cập nhật. Phần chưa đo ghi “chưa đo”.")
        self.report_status.setWordWrap(True)
        self.report_status.setStyleSheet("color:#546e7a")
        row.addWidget(self.report_latency_button)
        row.addWidget(self.report_export_button)
        row.addWidget(self.report_status, 1)
        lay.addLayout(row)
        return box

    def build_report_detail_boxes(self) -> list:
        boxes = []
        # 1. độ trễ
        b = QGroupBox("1. Độ trễ")
        lay = QVBoxLayout(b)
        self.report_latency_table = _table(("Nguồn", "Số mẫu", "TB", "p95", "Max"))
        lay.addWidget(self.report_latency_table)
        lay.addWidget(self._wrap_label("Tuổi dữ liệu = giờ laptop nhận − dấu thời gian lúc đo trên Pi (gồm cả lệch đồng hồ Pi/laptop, "
                             "đồng bộ NTP). “Gửi goal → robot chạy” đo trong Kiểm thử Nav2; “AI hỏi → đáp” đo khi AI bật."))
        boxes.append(b)
        # 2. odometry
        b = QGroupBox("2. Sai số odometry (so với thước đo) — định vị AMCL xem bảng “Sai số định vị” ở trên")
        lay = QVBoxLayout(b)
        row = QHBoxLayout()
        self.report_odom_kind = QComboBox()
        self.report_odom_kind.addItem("Đi thẳng (m)", "thẳng")
        self.report_odom_kind.addItem("Quay tại chỗ (°)", "quay")
        self.report_odom_start_button = QPushButton("Bắt đầu")
        self.report_odom_start_button.clicked.connect(self.start_odom_trial)
        self.report_odom_end_button = QPushButton("Kết thúc && nhập số đo thước")
        self.report_odom_end_button.setEnabled(False)
        self.report_odom_end_button.clicked.connect(self.finish_odom_trial)
        self.report_odom_hint = QLabel("Đánh dấu vị trí đầu bằng băng dính, bấm Bắt đầu, lái robot (tay cầm/bàn phím), "
                                       "dừng hẳn rồi bấm Kết thúc và nhập số đo thật.")
        self.report_odom_hint.setWordWrap(True)
        for w in (self.report_odom_kind, self.report_odom_start_button, self.report_odom_end_button):
            row.addWidget(w)
        row.addWidget(self.report_odom_hint, 1)
        lay.addLayout(row)
        self.report_odom_table = _table(("Lần", "Loại", "Thước", "Odom bánh xe", "Sai số bánh xe", "Odom EKF",
                                         "Sai số EKF", "Sai số EKF %"))
        lay.addWidget(self.report_odom_table)
        boxes.append(b)
        # 3. tránh vật cản
        b = QGroupBox("3. Tránh vật cản (tính từ Kiểm thử Nav2 ở trên)")
        lay = QVBoxLayout(b)
        self.report_avoid_label = QLabel("--")
        self.report_avoid_label.setWordWrap(True)
        lay.addWidget(self.report_avoid_label)
        lay.addWidget(self._wrap_label("Cách đo: đặt thùng/ghế chắn giữa đường đi rồi chạy Kiểm thử Nav2. Goal “gặp vật cản” khi LiDAR "
                             "thấy vật ≤ 0.5 m hoặc Nav2 phải recovery; né thành công = vẫn tới đích, không dừng do vật cản."))
        boxes.append(b)
        # 4. nhận diện
        b = QGroupBox("4. Nhận diện (YOLO + khoảng cách camera/LiDAR)")
        lay = QVBoxLayout(b)
        row = QHBoxLayout()
        row.addWidget(QLabel("Vật thật:"))
        self.report_detect_label = QComboBox()
        self.report_detect_label.setEditable(True)
        self.report_detect_label.addItems(DETECT_LABELS)
        row.addWidget(self.report_detect_label)
        row.addWidget(QLabel("Khoảng cách thước:"))
        self.report_detect_distance = QDoubleSpinBox()
        self.report_detect_distance.setRange(0.0, 10.0)
        self.report_detect_distance.setDecimals(2)
        self.report_detect_distance.setSingleStep(0.05)
        self.report_detect_distance.setValue(1.0)
        self.report_detect_distance.setSuffix(" m")
        row.addWidget(self.report_detect_distance)
        self.report_detect_button = QPushButton("Ghi lần thử")
        self.report_detect_button.clicked.connect(self.record_detection_trial)
        row.addWidget(self.report_detect_button)
        self.report_detect_status = QLabel("")
        self.report_detect_status.setWordWrap(True)
        row.addWidget(self.report_detect_status, 1)
        lay.addLayout(row)
        self.report_detect_table = _table(("Lần", "Vật thật", "Thước (m)", "YOLO thấy", "Đúng?", "Đo được (m)",
                                           "Sai số (m)", "YOLO (ms)"))
        lay.addWidget(self.report_detect_table)
        boxes.append(b)
        # 5. lệnh
        b = QGroupBox("5. Tỷ lệ thực thi lệnh đúng — lệnh ngôn ngữ tự nhiên / giọng nói (goal Nav2: ô “Tỷ lệ hoàn thành”)")
        lay = QVBoxLayout(b)
        self.report_cmd_table = _table(("Lần", "Câu lệnh (nhận dạng)", "AI hiểu", "Phản hồi", "Trễ (s)", "Đúng?"), 150)
        self.report_cmd_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.report_cmd_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.Stretch)
        lay.addWidget(self.report_cmd_table)
        row = QHBoxLayout()
        for text, value in (("✓ Đúng", True), ("✗ Sai", False), ("Bỏ chấm", None)):
            btn = QPushButton(text)
            btn.clicked.connect(lambda _=False, v=value: self.mark_selected_commands(v))
            row.addWidget(btn)
        clear = QPushButton("Xoá danh sách")
        clear.clicked.connect(self.clear_command_records)
        row.addWidget(clear)
        hint = QLabel("Bật AI, ra lệnh (gõ hoặc nói “robot …”); mỗi lệnh tự vào bảng. Quan sát robot rồi chọn dòng và chấm "
                      "Đúng/Sai. Lệnh “dừng” được thống kê riêng.")
        hint.setWordWrap(True)
        row.addWidget(hint, 1)
        lay.addLayout(row)
        boxes.append(b)
        self._report_connect_signals()
        return boxes

    def _report_connect_signals(self) -> None:
        sig = getattr(getattr(self, "ros", None), "signals", None)
        if sig is None:
            return
        if hasattr(sig, "ai_request"):
            sig.ai_request.connect(self.on_report_ai_request)
        sig.ai_reply.connect(self.on_report_ai_reply)
        sig.scene.connect(self.on_report_scene)
        sig.scene_status.connect(self.on_report_scene_status)

    # ------------------------------------------------------------------ 1. độ trễ
    def start_latency_probe(self) -> None:
        if self.report_latency_running:
            return
        self.report_latency_running = True
        self.report_latency_button.setEnabled(False)
        probe = LatencyProbe()
        for name, vals in self.report_latency.samples.items():          # giữ mẫu goal→chạy / AI đã có
            if not name.startswith(("LiDAR", "IMU", "Ping")):
                probe.samples[name] = list(vals)
        self.report_latency = probe
        if hasattr(self.ros, "latency_probe"):
            self.ros.latency_probe = probe
        threading.Thread(target=self._ping_pi, args=(probe,), daemon=True).start()
        self.report_status.setText(f"Đang đo độ trễ {LATENCY_PROBE_S:.0f} s — giữ robot đứng yên…")
        QTimer.singleShot(int(LATENCY_PROBE_S * 1000), self.finish_latency_probe)

    @staticmethod
    def _ping_pi(probe: LatencyProbe) -> None:
        try:
            out = subprocess.run(["ping", "-c", str(int(LATENCY_PROBE_S)), "-i", "1", "-W", "2", PI_TUNNEL_IP],
                                 capture_output=True, text=True, timeout=LATENCY_PROBE_S + 10).stdout
        except (OSError, subprocess.SubprocessError):
            return
        for ms in re.findall(r"time=([\d.]+) ms", out):
            probe.add("Ping tunnel Pi (RTT)", float(ms) / 1000.0)

    def finish_latency_probe(self) -> None:
        if hasattr(self.ros, "latency_probe"):
            self.ros.latency_probe = None
        self.report_latency_running = False
        self.report_latency_button.setEnabled(True)
        n = sum(len(v) for v in self.report_latency.samples.values())
        self.report_status.setText(f"Đo độ trễ xong: {n} mẫu." if n else
                                   "Không có mẫu nào — kiểm tra LiDAR/IMU/tunnel (app có thấy dữ liệu Pi không?).")
        self.refresh_report()

    def report_add_latency(self, name: str, seconds: Optional[float]) -> None:
        self.report_latency.add(name, seconds)
        self.refresh_report()

    # ------------------------------------------------------------------ 2. odometry
    def _odom_poses(self):
        return getattr(self.ros, "latest_odom_raw_pose", None), getattr(self.ros, "latest_odom_pose", None)

    def start_odom_trial(self) -> None:
        raw, ekf = self._odom_poses()
        if raw is None and ekf is None:
            self.report_odom_hint.setText("Chưa có /odom hoặc /odom_raw — bật app với robot đang kết nối.")
            return
        self.report_odom_start = (self.report_odom_kind.currentData(), raw, ekf)
        self.report_odom_start_button.setEnabled(False)
        self.report_odom_end_button.setEnabled(True)
        self.report_odom_hint.setText("Đang ghi… lái robot rồi dừng hẳn, sau đó bấm Kết thúc.")

    def finish_odom_trial(self, measured: Optional[float] = None) -> None:
        if self.report_odom_start is None:
            return
        kind, raw0, ekf0 = self.report_odom_start
        raw1, ekf1 = self._odom_poses()
        if measured is None or isinstance(measured, bool):
            unit = "m" if kind == "thẳng" else "độ"
            value, ok = QInputDialog.getDouble(self, "Số đo thước", f"Số đo thật ({unit}):", 1.0 if kind == "thẳng"
                                               else 360.0, 0.0, 10000.0, 3)
            if not ok:
                return
            measured = value
        self.report_odom_trials.append(odom_trial_from_poses(kind, measured, raw0, raw1, ekf0, ekf1))
        self.report_odom_start = None
        self.report_odom_start_button.setEnabled(True)
        self.report_odom_end_button.setEnabled(False)
        self.report_odom_hint.setText(f"Đã ghi lần {len(self.report_odom_trials)}.")
        self.refresh_report()

    # ------------------------------------------------------------------ 4. nhận diện
    def on_report_scene(self, scene: dict) -> None:
        self._report_last_scene = scene
        self._report_last_scene_t = time.monotonic()

    def on_report_scene_status(self, status: dict) -> None:
        if status.get("model_ms") is not None:
            self._report_last_model_ms = float(status["model_ms"])
            if len(self.report_latency.samples.get("YOLO suy luận", [])) < 2000:
                self.report_latency.add("YOLO suy luận", self._report_last_model_ms / 1000.0)

    def record_detection_trial(self) -> None:
        if self._report_last_scene is None or time.monotonic() - self._report_last_scene_t > SCENE_FRESH_S:
            self.report_detect_status.setText("Chưa có dữ liệu YOLO (/scene) mới — chạy bản đầy đủ: ./run_robot.sh")
            return
        trial = detection_trial_from_scene(self.report_detect_label.currentText(), self.report_detect_distance.value(),
                                           self._report_last_scene, self._report_last_model_ms)
        self.report_detections.append(trial)
        self.report_detect_status.setText("Nhận đúng." if trial.correct else
                                          f"Không thấy “{trial.truth_label}” (YOLO thấy: {', '.join(trial.detected_labels) or 'không gì'}).")
        self.refresh_report()

    # ------------------------------------------------------------------ 5. lệnh
    def on_report_ai_request(self, text: str) -> None:
        text = str(text or "").strip()
        if text:
            self.report_commands.append(CommandRecord(text, "", "", None))
            self._report_cmd_sent = time.monotonic()
            self.refresh_report()

    def on_report_ai_reply(self, data: dict) -> None:
        pending = next((c for c in reversed(self.report_commands) if not c.reply and not c.intent), None)
        if pending is None or not data.get("say"):
            return
        pending.intent = str(data.get("intent") or data.get("status") or "")
        pending.reply = str(data.get("say") or "")
        lat = data.get("latency_s")
        pending.latency_s = float(lat) if lat is not None else None
        if pending.latency_s is not None:
            self.report_latency.add("AI hỏi → đáp", pending.latency_s)
        self.refresh_report()

    def mark_selected_commands(self, value: Optional[bool]) -> None:
        rows = {i.row() for i in self.report_cmd_table.selectedIndexes()}
        for r in rows:
            if 0 <= r < len(self.report_commands):
                self.report_commands[r].correct = value
        self.refresh_report()

    def clear_command_records(self) -> None:
        self.report_commands.clear()
        self.refresh_report()

    # ------------------------------------------------------------------ tổng hợp
    def _report_rows(self):
        results = list(getattr(self, "motion_test_results", []) or [])
        summary = summarize_results(results, getattr(self, "motion_test_points", ()) or ())
        nav_resp = stats(r.response_s for r in results)
        ai_lat = stats(self.report_latency.samples.get("AI hỏi → đáp", []))
        probe = LatencyProbe({k: v for k, v in self.report_latency.samples.items() if k != "AI hỏi → đáp"})
        avoid = avoidance_summary(results)
        rows = summary_rows(probe, nav_resp, ai_lat, summary.endpoint, self.report_odom_trials, avoid,
                            self.report_detections, summary.completed, summary.attempts, self.report_commands)
        return rows, summary, avoid, nav_resp

    def refresh_report(self) -> None:
        if not hasattr(self, "report_summary_table"):
            return
        rows, summary, avoid, nav_resp = self._report_rows()
        _fill(self.report_summary_table, rows)
        lat_rows = [(n, s.n, fmt(s.mean * 1000, 0, " ms"), fmt(s.p95 * 1000, 0, " ms"), fmt(s.max * 1000, 0, " ms"))
                    for n, s in self.report_latency.table() if s.n]
        if nav_resp.n:
            lat_rows.append(("Gửi goal → robot bắt đầu chạy", nav_resp.n, fmt(nav_resp.mean, 2, " s"),
                             fmt(nav_resp.p95, 2, " s"), fmt(nav_resp.max, 2, " s")))
        _fill(self.report_latency_table, lat_rows)
        _fill(self.report_odom_table, [
            (i + 1, t.kind, fmt(t.measured, 3), fmt(t.odom_raw, 3), fmt(t.error("raw"), 3), fmt(t.odom_ekf, 3),
             fmt(t.error("ekf"), 3), fmt(t.error_pct("ekf"), 1, " %")) for i, t in enumerate(self.report_odom_trials)])
        self.report_avoid_label.setText(
            f"Goal: {avoid.goals} · gặp vật cản: {avoid.with_obstacle} · né thành công: {avoid.avoided} "
            f"({fmt(avoid.avoid_rate, 1, ' %')}) · dừng do vật cản: {avoid.collisions} · "
            f"khoảng cách vật cản nhỏ nhất: {fmt(avoid.min_clearance_m, 2, ' m')}")
        _fill(self.report_detect_table, [
            (i + 1, d.truth_label, fmt(d.truth_distance_m, 2), ", ".join(d.detected_labels) or "--",
             "Đúng" if d.correct else "Sai", fmt(d.detected_distance_m, 2), fmt(d.distance_error_m, 3),
             fmt(d.model_ms, 0)) for i, d in enumerate(self.report_detections)])
        _fill(self.report_cmd_table, [
            (i + 1, c.text, c.intent or "…", c.reply[:90], fmt(c.latency_s, 2),
             "--" if c.correct is None else ("Đúng" if c.correct else "Sai")) for i, c in enumerate(self.report_commands)])

    # ------------------------------------------------------------------ xuất
    def build_report_markdown(self) -> tuple[str, dict]:
        rows, summary, avoid, nav_resp = self._report_rows()
        now = _dt.datetime.now().strftime("%Y-%m-%d %H:%M")
        map_name = Path(str(self.nav_map_combo.currentData() or "")).name if hasattr(self, "nav_map_combo") else ""
        parts = [f"# Báo cáo số liệu đo — robot Mecanum\n\nThời điểm: {now}" + (f" · bản đồ: {map_name}" if map_name else ""),
                 "## Tổng hợp theo phiếu giao đề tài (mục 5)",
                 markdown_table(("Chỉ tiêu", "Số liệu đo", "Số mẫu"), rows)]
        csvs = {}
        lat_h = ("Nguồn", "Số mẫu", "TB (ms)", "p95 (ms)", "Max (ms)")
        lat_rows = [(n, s.n, fmt(s.mean * 1000, 1), fmt(s.p95 * 1000, 1), fmt(s.max * 1000, 1))
                    for n, s in self.report_latency.table() if s.n]
        if nav_resp.n:
            lat_rows.append(("Gửi goal → robot bắt đầu chạy", nav_resp.n, fmt(nav_resp.mean * 1000, 0),
                             fmt(nav_resp.p95 * 1000, 0), fmt(nav_resp.max * 1000, 0)))
        parts += ["## 1. Độ trễ", markdown_table(lat_h, lat_rows) if lat_rows else "_chưa đo_"]
        csvs["1_do_tre.csv"] = csv_text(lat_h, lat_rows)
        odom_h = ("Lần", "Loại", "Thước", "Odom bánh xe", "Sai số bánh xe", "Odom EKF", "Sai số EKF", "Sai số EKF %")
        odom_rows = [(i + 1, t.kind, fmt(t.measured, 3), fmt(t.odom_raw, 3), fmt(t.error("raw"), 3), fmt(t.odom_ekf, 3),
                      fmt(t.error("ekf"), 3), fmt(t.error_pct("ekf"), 2)) for i, t in enumerate(self.report_odom_trials)]
        loc_h = ("Đại lượng", "Số lần", "TB có dấu", "TB tuyệt đối", "Max", "Std")
        loc_rows = [(name, s.count, fmt(s.mean, 3), fmt(s.mean_abs, 3), fmt(s.max_abs, 3), fmt(s.std, 3))
                    for name, s in (("X (m)", summary.x), ("Y (m)", summary.y), ("Theta (°)", summary.theta),
                                    ("Điểm cuối (m)", summary.endpoint), ("Odom drift (m)", summary.odom_drift))
                    if s.count]
        parts += ["## 2. Sai số odometry / định vị", "### Odometry so với thước đo",
                  markdown_table(odom_h, odom_rows) if odom_rows else "_chưa đo_",
                  "### Định vị AMCL so với điểm đích (lần hoàn thành)",
                  markdown_table(loc_h, loc_rows) if loc_rows else "_chưa đo_"]
        csvs["2a_odometry.csv"] = csv_text(odom_h, odom_rows)
        csvs["2b_dinh_vi.csv"] = csv_text(loc_h, loc_rows)
        results = list(getattr(self, "motion_test_results", []) or [])
        nav_h = ("Lần", "Điểm", "Kết quả", "Điểm cuối (m)", "Min LiDAR (m)", "Gửi goal→chạy (s)", "Tới đích (s)",
                 "Recoveries", "Dừng do vật cản")
        nav_rows = [(i + 1, r.point_label, "Đạt" if r.success else "Lỗi", fmt(r.endpoint_error_m, 3),
                     fmt(r.min_clearance_m, 2), fmt(r.response_s, 2), fmt(r.latency_s, 1), r.recoveries,
                     "Có" if r.collision else "Không") for i, r in enumerate(results)]
        parts += ["## 3. Tránh vật cản",
                  f"Goal: {avoid.goals} · gặp vật cản: {avoid.with_obstacle} · né thành công: {avoid.avoided} "
                  f"({fmt(avoid.avoid_rate, 1, ' %')}) · dừng do vật cản: {avoid.collisions} · khoảng cách nhỏ nhất: "
                  f"{fmt(avoid.min_clearance_m, 2, ' m')}",
                  markdown_table(nav_h, nav_rows) if nav_rows else "_chưa chạy Kiểm thử Nav2_"]
        csvs["3_nav2_tung_lan.csv"] = csv_text(nav_h, nav_rows)
        det_h = ("Lần", "Vật thật", "Thước (m)", "YOLO thấy", "Đúng?", "Đo được (m)", "Sai số (m)", "YOLO (ms)")
        det_rows = [(i + 1, d.truth_label, fmt(d.truth_distance_m, 2), " / ".join(d.detected_labels) or "--",
                     "Đúng" if d.correct else "Sai", fmt(d.detected_distance_m, 2), fmt(d.distance_error_m, 3),
                     fmt(d.model_ms, 0)) for i, d in enumerate(self.report_detections)]
        parts += ["## 4. Nhận diện", markdown_table(det_h, det_rows) if det_rows else "_chưa đo_"]
        csvs["4_nhan_dien.csv"] = csv_text(det_h, det_rows)
        cmd_h = ("Lần", "Câu lệnh", "AI hiểu", "Phản hồi", "Trễ (s)", "Đúng?")
        cmd_rows = [(i + 1, c.text, c.intent, c.reply, fmt(c.latency_s, 2),
                     "--" if c.correct is None else ("Đúng" if c.correct else "Sai"))
                    for i, c in enumerate(self.report_commands)]
        judged = [c for c in self.report_commands if c.correct is not None]
        stops = [c for c in judged if c.is_stop]
        nav_line = (f"Goal Nav2 hoàn thành: {summary.completed}/{summary.attempts} "
                    f"({fmt(rate(summary.completed, summary.attempts), 1, ' %')})")
        cmd_line = (f"Lệnh NL/giọng nói đúng: {sum(c.correct for c in judged)}/{len(judged)} "
                    f"({fmt(rate(sum(c.correct for c in judged), len(judged)), 1, ' %')}); lệnh dừng đúng: "
                    f"{sum(c.correct for c in stops)}/{len(stops)}")
        parts += ["## 5. Tỷ lệ thực thi lệnh đúng", nav_line + "  \n" + cmd_line,
                  markdown_table(cmd_h, cmd_rows) if cmd_rows else "_chưa có lệnh_"]
        csvs["5_lenh.csv"] = csv_text(cmd_h, cmd_rows)
        return "\n\n".join(parts) + "\n", csvs

    def export_report(self, out_dir: Optional[Path] = None, downloads: Optional[Path] = None,
                      open_folder: bool = True) -> Optional[Path]:
        """Ghi ``~/robot_reports/<giờ>/`` rồi chép sang ``Downloads/robot_report_<giờ>/`` của Windows (WSL2)."""
        text, csvs = self.build_report_markdown()
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        folder = Path(out_dir) if out_dir else REPORT_DIR / stamp
        try:
            folder.mkdir(parents=True, exist_ok=True)
            (folder / "bao_cao.md").write_text(text, encoding="utf-8")
            for name, body in csvs.items():
                (folder / name).write_text(body, encoding="utf-8-sig")     # BOM ⇒ Excel đọc đúng tiếng Việt
        except OSError as exc:
            self.report_status.setText(f"Không ghi được báo cáo: {exc}")
            return None
        if downloads is None:
            from .sas_map_editor import windows_downloads_dir
            downloads = windows_downloads_dir()
        if downloads is None:
            self.report_status.setText(f"Không tìm thấy Downloads của Windows — báo cáo ở {folder}")
            return folder
        target = Path(downloads) / f"robot_report_{stamp}"
        try:
            shutil.copytree(folder, target, dirs_exist_ok=True)
        except OSError as exc:
            self.report_status.setText(f"Đã ghi {folder} nhưng không chép được sang Downloads: {exc}")
            return folder
        self.report_status.setText(f"Đã lưu vào Downloads: {target.name} (bao_cao.md + {len(csvs)} file CSV)")
        if open_folder:
            self._open_in_explorer(target)
        return target

    @staticmethod
    def _open_in_explorer(path: Path) -> None:
        explorer, wslpath = shutil.which("explorer.exe"), shutil.which("wslpath")
        if not explorer or not wslpath:
            return
        try:
            win = subprocess.run([wslpath, "-w", str(path)], capture_output=True, text=True, timeout=5).stdout.strip()
            if win:
                subprocess.Popen([explorer, win], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError):
            pass

    # ------------------------------------------------------------------ móc vào Kiểm thử Nav2
    def report_sample_nav_response(self, current: dict) -> None:
        """Gọi mỗi 100 ms khi đang chạy goal: lần đầu robot chuyển động ⇒ ghi độ trễ gửi goal → chạy."""
        if current is None or current.get("response_s") is not None:
            return
        twist = getattr(self.ros, "last_odom_twist", None)
        if not twist:
            return
        vx, vy, wz = (float(v) for v in twist)
        if math.hypot(vx, vy) >= NAV_MOVE_SPEED or abs(wz) >= NAV_MOVE_SPEED * 3:
            current["response_s"] = max(0.0, time.monotonic() - float(current["started_at"]))
