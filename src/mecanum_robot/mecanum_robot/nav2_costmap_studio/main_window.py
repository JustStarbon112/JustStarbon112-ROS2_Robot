"""Cửa sổ Nav2 Costmap Studio — sửa map, vùng chi phí ảo, costmap offline.

Không gửi goal, không publish ``cmd_vel``, không gọi service reload, không restart
AMCL/Nav2. Nút Lưu chỉ ghi bản mới; checkbox ghi runtime cần xác nhận riêng.
"""
from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import yaml
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QImage, QKeySequence, QPixmap
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFileDialog, QFormLayout, QGroupBox,
    QHBoxLayout, QLabel, QListWidget, QMainWindow, QMessageBox, QPushButton, QShortcut,
    QSpinBox, QSplitter, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
)

from .. import costmap_preview, map_cleanup, map_normalizer, nav2_virtual
from ..costmap_palette import rviz_costmap_byte_rgb, virtual_distinct_rgb
from ..costmap_preview import OFFLINE_LABEL, CostmapSources
from ..map_normalizer import WorkingNormalizeParams
from ..dashboard_map.map_view import RouteMapView
from ..virtual_geometry import VirtualGeometryError, VirtualGeometryStore
from .map_io import (
    gray_to_qimage, classes_from_canvas, qimage_to_gray, read_map_config, save_map_copy,
)
from .profile import (
    COST_CHOICES, DEFAULT_PRESET, PRESETS, PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT,
    STUDIO_DIR, CostmapStudioProfile, apply_to_nav2_params_file, read_profile, write_profile,
)


def _spin(value: float, minimum: float, maximum: float, step: float) -> QDoubleSpinBox:
    widget = QDoubleSpinBox()
    widget.setRange(minimum, maximum)
    widget.setSingleStep(step)
    widget.setDecimals(3)
    widget.setValue(float(value))
    return widget


PREVIEW_PALETTE_LABEL = "Static + Inflation = RViz costmap (khớp file zip)"
PREVIEW_PALETTE_DUAL_LABEL = (
    "Static + Inflation = RViz costmap · "
    "Lớp chi phí ảo + Inflation = Virtual Distinct (Sherif Fathey remap)"
)
PREVIEW_HATCH_STEP = 8


class CostmapPreviewDialog(QDialog):
    """Xem trước offline — static RViz, virtual/layer + halo Virtual Distinct (ADR-074)."""

    def __init__(self, grid: np.ndarray, mode: str, stats: str, parent=None, *,
                 sources: CostmapSources | None = None,
                 palette_label: str = PREVIEW_PALETTE_LABEL):
        super().__init__(parent)
        self.setWindowTitle(f"Xem trước costmap — {mode}")
        self.resize(860, 740)
        self._grid = np.asarray(grid).copy()
        self._sources = sources
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(OFFLINE_LABEL))

        palette_row = QHBoxLayout()
        palette_row.addWidget(QLabel("Bảng màu:"))
        palette_row.addWidget(QLabel(palette_label))
        palette_row.addStretch(1)
        layout.addLayout(palette_row)

        self.image_label = QLabel()
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setMinimumSize(480, 360)
        layout.addWidget(self.image_label, 1)
        layout.addWidget(QLabel(stats))
        self.legend_label = QLabel()
        self.legend_label.setTextFormat(Qt.RichText)
        self.legend_label.setWordWrap(True)
        self.legend_label.setVisible(sources is not None)
        if sources is not None:
            self.legend_label.setText(self._legend_html(sources))
        layout.addWidget(self.legend_label)
        close = QPushButton("Đóng")
        close.clicked.connect(self.close)
        layout.addWidget(close)
        self.set_image(self._grid)

    @staticmethod
    def _legend_html(sources: CostmapSources) -> str:
        items = (
            ("Static+Inflation 254", rviz_costmap_byte_rgb(254)),
            ("Static+Inflation 253", rviz_costmap_byte_rgb(253)),
            ("Ảo+Inflation 254", virtual_distinct_rgb(254)),
            ("Ảo+Inflation 253", virtual_distinct_rgb(253)),
            ("Ảo 200", virtual_distinct_rgb(200)),
            ("Ảo 128", virtual_distinct_rgb(128)),
            ("Ảo 50", virtual_distinct_rgb(50)),
            ("Chồng lấp", (255, 255, 255)),
        )
        stats = costmap_preview.source_mask_stats(sources)
        parts = ["<div style='font-size:11px'>"]
        for label, colour in items:
            hex_colour = "#%02x%02x%02x" % tuple(colour)
            parts.append(
                f"<span style='white-space:nowrap;margin-right:8px'>"
                f"<span style='background:{hex_colour};border:1px solid #555;"
                f"display:inline-block;width:10px;height:10px'></span> {label}</span>"
            )
        parts.append(
            "<br><b>Static + Inflation (RViz):</b> "
            f"seed {stats['static_seed_cells']} · inflation {stats['static_inflation_cells']}"
        )
        parts.append(
            "<br><b>Lớp chi phí ảo + Inflation (Sherif Fathey):</b> "
            f"raw {stats['virtual_raw_cells']} · seed {stats['virtual_seed_cells']} · "
            f"halo {stats['virtual_inflation_cells']}"
        )
        parts.append(f"<br><b>Chồng lấp (hatch trắng):</b> {stats['overlap_cells']}")
        parts.append("</div>")
        return "".join(parts)

    def set_image(self, grid: np.ndarray) -> None:
        cost = np.clip(np.asarray(grid, dtype=np.int16), 0, 255).astype(np.uint8)
        if self._sources is None:
            lut = np.array([rviz_costmap_byte_rgb(i) for i in range(256)], dtype=np.uint8)
            rgb = lut[cost]
        else:
            static_lut = np.array([rviz_costmap_byte_rgb(i) for i in range(256)],
                                  dtype=np.uint8)
            virtual_lut = np.array([virtual_distinct_rgb(i) for i in range(255)],
                                   dtype=np.uint8)
            rgb = static_lut[cost]
            virtual_owned = self._sources.virtual_owner & (cost > 0)
            rgb[virtual_owned] = virtual_lut[cost[virtual_owned]]
            # Hatch trắng chỉ ở vùng chồng lấp static/virtual; không đổi cost.
            rows, cols = np.indices(cost.shape)
            hatch = self._sources.overlap & (((rows + cols) % PREVIEW_HATCH_STEP) == 0)
            rgb[hatch] = np.asarray((255, 255, 255), dtype=np.uint8)
        height, width = rgb.shape[:2]
        scale = max(1, math.ceil(max(height, width) / 1200))
        if scale > 1:
            rgb = cv2.resize(rgb, (max(1, width // scale), max(1, height // scale)),
                             interpolation=cv2.INTER_NEAREST)
        height, width = rgb.shape[:2]
        image = QImage(rgb.data, width, height, 3 * width, QImage.Format_RGB888).copy()
        self.image_label.setPixmap(QPixmap.fromImage(image))


class MainWindow(QMainWindow):
    """Giao diện chính gồm canvas chung + 4 nhóm điều khiển."""

    def __init__(self, map_yaml: str | None = None):
        super().__init__()
        self.setWindowTitle("Nav2 Costmap Studio — Offline / Chưa xác minh runtime")
        self.resize(1280, 800)
        self.view = RouteMapView()
        self.view.route_draw_enabled = False
        self.view.node_select_enabled = False
        self.view.interactive_goal = False
        self.view.virtual_shape_finished.connect(self._on_virtual_shape)
        self.view.map_edited.connect(self._on_map_edited)

        self.shapes = VirtualGeometryStore()
        self.profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
        self.current_map_yaml: Path | None = None
        self.map_config: dict = {}
        self.preview_dialog: CostmapPreviewDialog | None = None
        self._build_ui()
        if map_yaml:
            self.load_map(map_yaml)

    # -- UI ------------------------------------------------------------------
    def _build_ui(self) -> None:
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self.view)
        tabs = QTabWidget()
        tabs.addTab(self._map_tab(), "Bản đồ")
        tabs.addTab(self._virtual_tab(), "Lớp chi phí ảo")
        tabs.addTab(self._costmap_tab(), "Costmap & Inflation")
        tabs.addTab(self._profile_tab(), "Profile & Preview")
        tabs.setMinimumWidth(390)
        splitter.addWidget(tabs)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        self.setCentralWidget(splitter)
        self.statusBar().showMessage("Chưa mở bản đồ — mọi thao tác đều offline")

        shortcut = QShortcut(QKeySequence("Ctrl+P"), self)
        shortcut.activated.connect(self.show_preview)

    def _map_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        group = QGroupBox("CHỈNH SỬA BẢN ĐỒ (working copy)")
        form = QFormLayout(group)
        self.brush_spin = QSpinBox()
        self.brush_spin.setRange(1, 25)
        self.brush_spin.setValue(2)
        form.addRow("Kích thước bút (px)", self.brush_spin)
        self.outside_check = QCheckBox("Xóa chi tiết ngoài map khi làm sạch")
        self.outside_check.setChecked(True)
        form.addRow("Làm sạch", self.outside_check)
        self.wall_thickness_spin = _spin(3.0, 1.0, 8.0, 0.5)
        self.max_reduction_spin = _spin(45.0, 0.0, 70.0, 5.0)
        form.addRow("Độ dày tường mục tiêu (cm)", self.wall_thickness_spin)
        form.addRow("Giảm tối đa (%)", self.max_reduction_spin)
        buttons = QHBoxLayout()
        self.brush_btn = QPushButton("Bút vẽ")
        self.eraser_btn = QPushButton("Bút xóa")
        self.stop_edit_btn = QPushButton("Dừng sửa")
        for button in (self.brush_btn, self.eraser_btn, self.stop_edit_btn):
            buttons.addWidget(button)
        layout.addWidget(group)
        layout.addLayout(buttons)
        self.brush_btn.clicked.connect(lambda: self._set_edit_tool("brush", 255))
        self.eraser_btn.clicked.connect(lambda: self._set_edit_tool("brush", 0))
        self.stop_edit_btn.clicked.connect(self._stop_edit)

        actions = [
            ("Mở bản đồ", self.open_map),
            ("LÀM SẠCH BẢN ĐỒ", self.clean_map),
            ("CHUẨN HÓA 2D (tường mảnh hơn)", self.normalize_map),
            ("Hoàn tác", self.undo_map),
            ("Làm lại", self.redo_map),
            ("Xóa vùng chọn", self.clear_selection),
        ]
        for label, handler in actions:
            button = QPushButton(label)
            button.clicked.connect(handler)
            layout.addWidget(button)
        layout.addStretch(1)
        layout.addWidget(QLabel("Mọi thay đổi chỉ nằm trong working copy; Lưu sẽ tạo file mới."))
        return widget

    def _virtual_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        group = QGroupBox("LỚP CHI PHÍ ẢO — SHERIF FATHEY (nav2_virtual_layer)")
        form = QFormLayout(group)
        self.cost_combo = QComboBox()
        for label, cost in COST_CHOICES:
            self.cost_combo.addItem(label, cost)
        self.thickness_spin = _spin(0.05, 0.0, 1.0, 0.01)
        form.addRow("Mức cost", self.cost_combo)
        form.addRow("Bán kính nét (m)", self.thickness_spin)
        layout.addWidget(group)

        buttons = QHBoxLayout()
        for label, kind in (("Vẽ polygon", "polygon"), ("Vẽ đường", "line"), ("Vẽ tròn", "circle")):
            button = QPushButton(label)
            button.clicked.connect(lambda _checked=False, k=kind: self._begin_virtual(k))
            buttons.addWidget(button)
        layout.addLayout(buttons)
        stop = QPushButton("Dừng vẽ")
        stop.clicked.connect(self._stop_virtual)
        layout.addWidget(stop)

        self.shape_list = QListWidget()
        self.shape_list.itemDoubleClicked.connect(self._toggle_shape)
        layout.addWidget(self.shape_list)
        row = QHBoxLayout()
        for label, handler in (
            ("Bật/Tắt", self._toggle_shape),
            ("Xoá", self._remove_shape),
            ("Hoàn tác hình", self._undo_shape),
            ("Xoá tất cả", self._clear_shapes),
        ):
            button = QPushButton(label)
            button.clicked.connect(handler)
            row.addWidget(button)
        layout.addLayout(row)
        layout.addWidget(QLabel(
            "Cost 254 nằm trước inflation_layer ⇒ được phình như tường. "
            "Cost < 254 là lớp phủ cố định, không bị inflation."
        ))
        layout.addWidget(QLabel(
            "Mọi hình ảo dùng Virtual Distinct, khác màu static/inflation RViz. "
            "Chỉ cost 254 được inflation; 200/128/50 là lớp phủ cố định."
        ))
        return widget

    def _costmap_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        self.preset_combo = QComboBox()
        for name in PRESETS:
            self.preset_combo.addItem(name, name)
        self.preset_combo.setCurrentText(DEFAULT_PRESET)
        self.inscribed_spin = _spin(0.14, 0.05, 1.0, 0.01)
        self.global_inflation_spin = _spin(0.34, 0.05, 1.5, 0.01)
        self.local_inflation_spin = _spin(0.34, 0.05, 1.5, 0.01)
        self.mppi_inflation_spin = _spin(0.34, 0.05, 1.5, 0.01)
        self.scaling_spin = _spin(3.0, 0.1, 100.0, 0.1)
        self.virtual_inflation_spin = _spin(0.34, 0.05, 1.5, 0.01)
        self.virtual_scaling_spin = _spin(3.0, 0.1, 100.0, 0.1)

        static_group = QGroupBox("LỚP INFLATION TĨNH — SAU SLAM (RViz)")
        static_group.setToolTip(
            "Áp cho vật cản tĩnh sau SLAM. Giảm inflation_radius_m hoặc tăng "
            "cost_scaling_factor để inflation không chiếm đường đi của robot."
        )
        static_form = QFormLayout(static_group)
        static_form.addRow("Preset", self.preset_combo)
        static_form.addRow("inscribed_radius_m", self.inscribed_spin)
        static_form.addRow("inflation_radius_m (global)", self.global_inflation_spin)
        static_form.addRow("cost_scaling_factor", self.scaling_spin)
        advanced = QGroupBox("Nâng cao — local / MPPI (cùng baseline tĩnh)")
        advanced_form = QFormLayout(advanced)
        advanced_form.addRow("local inflation_radius_m", self.local_inflation_spin)
        advanced_form.addRow("MPPI inflation_radius_m", self.mppi_inflation_spin)
        static_form.addRow(advanced)
        layout.addWidget(static_group)

        virtual_group = QGroupBox("LỚP CHI PHÍ ẢO + INFLATION — SHERIF FATHEY")
        virtual_group.setToolTip(
            "Áp riêng cho polygon Lớp chi phí ảo của Sherif Fathey. Chỉ cost 254 "
            "được inflation; chỉnh ở đây để không làm mất hành lang đi lại."
        )
        virtual_form = QFormLayout(virtual_group)
        virtual_form.addRow("virtual_inflation_radius_m", self.virtual_inflation_spin)
        virtual_form.addRow("virtual_cost_scaling_factor", self.virtual_scaling_spin)
        layout.addWidget(virtual_group)

        layout.addWidget(QLabel(
            "Nav2: cost = 252·exp(−k·(d − inscribed)); inflation_radius chỉ là điểm cắt. "
            "Hai nhóm trên chỉnh độc lập trong offline preview."
        ))
        self.footprint_label = QLabel("")
        self.footprint_label.setWordWrap(True)
        layout.addWidget(self.footprint_label)
        self.preset_combo.currentTextChanged.connect(self._on_preset_changed)
        for spin in (
            self.inscribed_spin, self.global_inflation_spin, self.local_inflation_spin,
            self.mppi_inflation_spin, self.scaling_spin, self.virtual_inflation_spin,
            self.virtual_scaling_spin,
        ):
            spin.valueChanged.connect(self._read_cost_widgets)
        layout.addStretch(1)
        return widget

    def _profile_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        self.preview_mode = QComboBox()
        for mode in costmap_preview.PREVIEW_MODES:
            self.preview_mode.addItem(mode, mode)
        self.preview_mode.setCurrentText("Combined Costmap")
        form = QFormLayout()
        form.addRow("Chế độ xem trước", self.preview_mode)

        self.runtime_check = QCheckBox("Ghi đè nav2_params.yaml (cần xác nhận, mặc định TẮT)")
        self.runtime_check.setChecked(False)
        form.addRow("Runtime", self.runtime_check)
        layout.addLayout(form)

        preview_btn = QPushButton("XEM TRƯỚC COSTMAP (Ctrl+P)")
        preview_btn.clicked.connect(self.show_preview)
        layout.addWidget(preview_btn)
        save_btn = QPushButton("LƯU BẢN MỚI (không ghi đè map)")
        save_btn.clicked.connect(self.save_all)
        layout.addWidget(save_btn)
        load_btn = QPushButton("Nạp profile/forms có sẵn cạnh map")
        load_btn.clicked.connect(self.load_existing_profile)
        layout.addWidget(load_btn)

        self.save_log = QTextEdit()
        self.save_log.setReadOnly(True)
        self.save_log.setPlaceholderText("Kết quả lưu và cảnh báo hiện ở đây.")
        layout.addWidget(self.save_log, 1)
        layout.addWidget(QLabel(OFFLINE_LABEL))
        return widget

    # -- Map -----------------------------------------------------------------
    def open_map(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Mở bản đồ occupancy", str(Path.home() / "maps"), "Map YAML (*.yaml *.yml)"
        )
        if path:
            self.load_map(path)

    def load_map(self, path: str | Path) -> None:
        source = Path(path).expanduser().resolve()
        self.view.load_map(str(source))
        self.current_map_yaml = source
        self.map_config = read_map_config(source)
        self.profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET, map_yaml=str(source))
        self.profile.global_costmap["resolution"] = float(self.view.resolution)
        self.shapes = VirtualGeometryStore()
        self.view.virtual_shapes = []
        self._sync_cost_widgets()
        self._refresh_shape_list()
        self._update_footprint_label()
        self.statusBar().showMessage(f"Đã mở {source.name} — working copy, chưa lưu")

    def _set_edit_tool(self, tool: str, value: int) -> None:
        self.view.stop_virtual_draw()
        self.view.edit_tool = tool
        self.view.paint_value = int(value)
        self.view.brush_size = int(self.brush_spin.value())
        self.view.set_edit_mode(True)
        self.statusBar().showMessage("Bút vẽ" if value else "Bút xóa")

    def _stop_edit(self) -> None:
        self.view.set_edit_mode(False)
        self.statusBar().showMessage("Đã dừng sửa map")

    def _on_map_edited(self) -> None:
        self.view.brush_size = int(self.brush_spin.value())
        self.statusBar().showMessage("Working map đã đổi — nhớ Lưu bản mới")

    def undo_map(self) -> None:
        if self.view.undo_edit():
            self.statusBar().showMessage("Đã hoàn tác map")
        else:
            self.statusBar().showMessage("Không có thao tác map để hoàn tác")

    def redo_map(self) -> None:
        if self.view.redo_edit():
            self.statusBar().showMessage("Đã làm lại map")
        else:
            self.statusBar().showMessage("Không có thao tác map để làm lại")

    def clear_selection(self) -> None:
        self.view.clear_selection()
        self.statusBar().showMessage("Đã xóa vùng chọn")

    def clean_map(self) -> None:
        if not self.current_map_yaml:
            QMessageBox.warning(self, "Chưa mở map", "Hãy mở bản đồ trước.")
            return
        try:
            classes = classes_from_canvas(self.view, self.map_config)
            result = map_cleanup.clean_working_map(classes, float(self.view.resolution))
            if not result.accepted:
                reasons = "; ".join(result.reasons or ["guardrail từ chối"])
                self.statusBar().showMessage(f"Không áp Làm sạch: {reasons}")
                return
            cleaned = result.classes
            outside_removed = int(result.report.get("outside_cells", 0))
            if self.outside_check.isChecked():
                margin = max(2, int(math.ceil(0.05 / max(float(self.view.resolution), 1e-6))))
                cleaned, extra = map_cleanup.clear_outside_walls(cleaned, margin_cells=margin)
                outside_removed += extra
            free, occupied, negate = self._thresholds()
            gray = map_cleanup.gray_from_classes(cleaned, free, occupied, negate)
            self._replace_canvas(gray)
            self.statusBar().showMessage(
                f"Đã làm sạch working map — ngoài map: {outside_removed} ô, "
                f"tổng đổi: {int(np.count_nonzero(cleaned != classes))} ô (chưa ghi file)"
            )
        except Exception as exc:  # noqa: BLE001
            QMessageBox.warning(self, "Làm sạch", str(exc))

    def normalize_map(self) -> None:
        if not self.current_map_yaml:
            QMessageBox.warning(self, "Chưa mở map", "Hãy mở bản đồ trước.")
            return
        try:
            classes = classes_from_canvas(self.view, self.map_config)
            params = WorkingNormalizeParams(
                target_thickness_cm=float(self.wall_thickness_spin.value()),
                max_reduction_pct=float(self.max_reduction_spin.value()),
            )
            result = map_normalizer.normalize_working_map(
                classes, float(self.view.resolution), params)
            if not result.accepted:
                reasons = "; ".join(result.reasons or ["guardrail từ chối"])
                self.statusBar().showMessage(f"Không áp Chuẩn hóa 2D: {reasons}")
                return
            free, occupied, negate = self._thresholds()
            gray = map_cleanup.gray_from_classes(result.classes, free, occupied, negate)
            self._replace_canvas(gray)
            self.statusBar().showMessage(
                f"Đã chuẩn hóa 2D — tường {params.target_thickness_cm:g} cm, "
                f"giảm tối đa {params.max_reduction_pct:g}%, đổi {result.changed_cells} ô "
                f"(resolution giữ nguyên, chưa ghi file)"
            )
        except ValueError as exc:
            self.statusBar().showMessage(str(exc))
        except Exception as exc:  # noqa: BLE001
            QMessageBox.warning(self, "Chuẩn hóa", str(exc))

    def _replace_canvas(self, gray: np.ndarray) -> None:
        self.view._remember_image()
        self.view.map_image = gray_to_qimage(gray).convertToFormat(QImage.Format_RGB32)
        self.view.update()
        self.view.map_edited.emit()

    def _thresholds(self) -> tuple[float, float, bool]:
        from .map_io import map_thresholds
        return map_thresholds(self.map_config or read_map_config(str(self.current_map_yaml)))

    # -- Virtual shapes ------------------------------------------------------
    def _begin_virtual(self, kind: str) -> None:
        cost = int(self.cost_combo.currentData() or 254)
        thickness = float(self.thickness_spin.value())
        self.view.begin_virtual_draw(kind, cost=cost, thickness_m=thickness)
        self.statusBar().showMessage(f"Đang vẽ {kind} — click để thêm điểm, double-click để đóng")

    def _stop_virtual(self) -> None:
        self.view.stop_virtual_draw()
        self.statusBar().showMessage("Đã dừng vẽ vùng ảo")

    def _on_virtual_shape(self, payload: dict) -> None:
        kind = str(payload.get("kind") or "polygon")
        if kind == "rectangle":
            kind = "polygon"
        try:
            shape = self.shapes.add(
                kind,
                payload.get("points") or [],
                cost=int(payload.get("cost", 254)),
                thickness_m=float(payload.get("thickness_m", 0.0)),
                radius_m=float(payload.get("radius_m", 0.0)),
                closed=bool(payload.get("closed", kind == "polygon")),
                name=f"Vùng {len(self.shapes) + 1}",
            )
        except VirtualGeometryError as exc:
            QMessageBox.warning(self, "Vùng ảo", str(exc))
            return
        self.view.selected_virtual_id = shape.id
        self._sync_shapes_to_canvas()
        self.statusBar().showMessage(f"Đã thêm #{shape.id} cost={shape.cost}")

    def _sync_shapes_to_canvas(self) -> None:
        self.view.virtual_shapes = list(self.shapes.shapes)
        self.view.update()
        self._refresh_shape_list()

    def _refresh_shape_list(self) -> None:
        self.shape_list.clear()
        for shape in self.shapes.shapes:
            prefix = "✓" if shape.enabled else "✗"
            self.shape_list.addItem(f"{prefix} #{shape.id} · {shape.kind} · cost {shape.cost} · {shape.name}")

    def _selected_shape_id(self) -> int | None:
        row = self.shape_list.currentRow()
        if row < 0 or row >= len(self.shapes.shapes):
            return None
        return int(self.shapes.shapes[row].id)

    def _toggle_shape(self) -> None:
        shape_id = self._selected_shape_id()
        if shape_id is None:
            return
        shape = self.shapes.get(shape_id)
        if shape is not None:
            self.shapes.update(shape_id, enabled=not shape.enabled)
            self._sync_shapes_to_canvas()

    def _remove_shape(self) -> None:
        shape_id = self._selected_shape_id()
        if shape_id is not None and self.shapes.remove(shape_id):
            self._sync_shapes_to_canvas()

    def _undo_shape(self) -> None:
        if self.shapes.undo():
            self._sync_shapes_to_canvas()
        else:
            self.statusBar().showMessage("Không có thao tác hình học để hoàn tác")

    def _clear_shapes(self) -> None:
        self.shapes.clear()
        self._sync_shapes_to_canvas()

    # -- Costmap -------------------------------------------------------------
    def _on_preset_changed(self, name: str) -> None:
        self.profile = CostmapStudioProfile.from_preset(
            name, map_yaml=self.profile.map_yaml)
        self.profile.write_runtime_params = self.runtime_check.isChecked()
        if self.current_map_yaml:
            self.profile.global_costmap["resolution"] = float(self.view.resolution)
        self._sync_cost_widgets()

    def _sync_cost_widgets(self) -> None:
        widgets = (
            (self.inscribed_spin, self.profile.inscribed_radius_m),
            (self.global_inflation_spin, self.profile.inflation_radius_m),
            (self.local_inflation_spin, self.profile.local_inflation_radius_m),
            (self.mppi_inflation_spin, self.profile.mppi_inflation_radius_m),
            (self.scaling_spin, self.profile.cost_scaling_factor),
            (self.virtual_inflation_spin, self.profile.virtual_inflation_radius_m),
            (self.virtual_scaling_spin, self.profile.virtual_cost_scaling_factor),
        )
        for widget, value in widgets:
            widget.blockSignals(True)
            widget.setValue(float(value))
            widget.blockSignals(False)
        self.preset_combo.blockSignals(True)
        index = self.preset_combo.findData(self.profile.preset_selected)
        if index >= 0:
            self.preset_combo.setCurrentIndex(index)
        self.preset_combo.blockSignals(False)
        self._update_footprint_label()

    def _read_cost_widgets(self) -> None:
        self.profile.inscribed_radius_m = float(self.inscribed_spin.value())
        self.profile.inflation_radius_m = float(self.global_inflation_spin.value())
        self.profile.local_inflation_radius_m = float(self.local_inflation_spin.value())
        self.profile.mppi_inflation_radius_m = float(self.mppi_inflation_spin.value())
        self.profile.cost_scaling_factor = float(self.scaling_spin.value())
        self.profile.virtual_inflation_radius_m = float(self.virtual_inflation_spin.value())
        self.profile.virtual_cost_scaling_factor = float(self.virtual_scaling_spin.value())
        self.profile.preset_selected = "Custom"
        self._update_footprint_label()

    def _update_footprint_label(self) -> None:
        points = ", ".join(f"[{x:.3f}, {y:.3f}]" for x, y in self.profile.footprint)
        self.footprint_label.setText(f"Footprint từ vehicle.yaml: {points}")

    # -- Preview / Save ------------------------------------------------------
    def show_preview(self) -> None:
        if not self.current_map_yaml:
            QMessageBox.warning(self, "Chưa mở map", "Hãy mở bản đồ trước khi xem trước.")
            return
        try:
            classes = classes_from_canvas(self.view, self.map_config)
            mode = str(self.preview_mode.currentData() or "Combined Costmap")
            grid, params = costmap_preview.build_preview_grid(
                classes,
                float(self.view.resolution),
                shapes=self.shapes.active_shapes(),
                params=self.profile.to_preview_params(),
                origin=self.view.origin,
                mode=mode,
            )
            dual = (
                self.profile.preview_color_mode
                == PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
                and mode in ("Combined Costmap", "Virtual Layer Only")
            )
            sources = None
            if dual:
                _, _, sources = costmap_preview.build_cost_grid_with_sources(
                    classes,
                    float(self.view.resolution),
                    shapes=self.shapes.active_shapes(),
                    params=self.profile.to_preview_params(),
                    origin=self.view.origin,
                    include_virtual=True,
                    include_inflation=True,
                )
            vals, counts = np.unique(np.asarray(grid), return_counts=True)
            stats = " | ".join(
                f"cost {int(v)}: {int(c)}" for v, c in zip(vals[-6:], counts[-6:])
            )
            metrics = costmap_preview.preview_stats(
                classes, float(self.view.resolution), params,
                shapes=self.shapes.active_shapes(), origin=self.view.origin, mode=mode,
            )
            stats += (f" | static k={params.cost_scaling_factor:g}, "
                      f"r={params.inflation_radius_m:g} m | "
                      f"virtual k={params.virtual_cost_scaling_factor:g}, "
                      f"r={params.virtual_inflation_radius_m:g} m | "
                      f"khe hở sau inflation≈{metrics['clearance_after_inflation_m']:.2f} m")
            palette_label = PREVIEW_PALETTE_DUAL_LABEL if sources is not None \
                else PREVIEW_PALETTE_LABEL
            self.preview_dialog = CostmapPreviewDialog(
                grid, mode, stats, self, sources=sources, palette_label=palette_label,
            )
            self.preview_dialog.show()
            suffix = (" — Static RViz + Virtual Distinct" if sources is not None
                      else " — bảng màu RViz costmap (khớp zip)")
            self.statusBar().showMessage(
                f"Xem trước {mode}{suffix} — offline"
            )
        except Exception as exc:  # noqa: BLE001
            QMessageBox.warning(self, "Xem trước", str(exc))

    def load_existing_profile(self) -> None:
        if not self.current_map_yaml:
            QMessageBox.warning(self, "Chưa mở map", "Hãy mở bản đồ trước.")
            return
        stem = Path(self.current_map_yaml).stem
        directory = Path(self.current_map_yaml).parent
        profile_path = directory / f"{stem}_costmap_profile.yaml"
        forms_path = directory / f"{stem}_virtual_forms.yaml"
        messages = []
        if profile_path.is_file():
            self.profile = read_profile(profile_path)
            messages.append(f"Đã nạp {profile_path.name}")
        else:
            messages.append(f"Không có {profile_path.name}")
        if forms_path.is_file():
            self.shapes = VirtualGeometryStore.from_yaml(forms_path)
            messages.append(f"Đã nạp {forms_path.name}")
        else:
            messages.append(f"Không có {forms_path.name}")
        self._sync_cost_widgets()
        self._sync_shapes_to_canvas()
        self.save_log.setPlainText("\n".join(messages))

    def save_all(self) -> None:
        if not self.current_map_yaml:
            QMessageBox.warning(self, "Chưa mở map", "Hãy mở bản đồ trước khi lưu.")
            return
        try:
            self.profile.write_runtime_params = bool(self.runtime_check.isChecked())
            stem = f"{Path(self.current_map_yaml).stem}_studio"
            directory = STUDIO_DIR / Path(self.current_map_yaml).stem
            directory.mkdir(parents=True, exist_ok=True)

            saved_map = save_map_copy(self.view, directory, stem)
            self.profile.map_yaml = str(saved_map["yaml"])
            self.profile.global_costmap["resolution"] = float(self.view.resolution)

            forms_path = directory / f"{stem}_virtual_forms.yaml"
            forms_path = self._unique_file(forms_path)
            self.shapes.to_yaml(
                forms_path,
                header=f"Map: {saved_map['yaml']}\nNav2 Costmap Studio — offline only",
            )

            profile_path = directory / f"{stem}_costmap_profile.yaml"
            profile_path = self._unique_file(profile_path)
            write_profile(profile_path, self.profile)

            ok, message = nav2_virtual.save_local(forms_path, saved_map["yaml"], profile_path)
            lines = [
                f"Map mới: {saved_map['yaml']}",
                f"Hình học ảo: {forms_path}",
                f"Profile: {profile_path}",
                message if ok else f"LỖI copy sang path ổn định: {message}",
                "Không gọi reload_shapes / không restart Nav2 / không gửi goal.",
            ]

            if self.profile.write_runtime_params:
                reply = QMessageBox.question(
                    self, "Xác nhận ghi runtime",
                    "Bạn đã bật 'Ghi đè nav2_params.yaml'. Hành động này ghi file cấu hình "
                    "runtime sau khi backup, nhưng KHÔNG restart Nav2. Tiếp tục?",
                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
                )
                if reply == QMessageBox.Yes:
                    params_path = Path(__file__).resolve().parents[2] / "config" / "nav2_params.yaml"
                    written, warnings = apply_to_nav2_params_file(params_path, profile_path)
                    lines.append(f"Đã ghi (có backup): {written}")
                    lines.extend(f"Cảnh báo: {w}" for w in warnings)
                else:
                    lines.append("Đã bỏ qua ghi runtime theo xác nhận của bạn.")
            self.save_log.setPlainText("\n".join(lines))
            self.statusBar().showMessage(f"Đã lưu bản mới tại {directory}")
        except Exception as exc:  # noqa: BLE001
            QMessageBox.warning(self, "Lưu", str(exc))
            self.save_log.setPlainText(f"LỖI: {exc}")

    @staticmethod
    def _unique_file(path: Path) -> Path:
        if not path.exists():
            return path
        counter = 1
        while True:
            candidate = path.with_name(f"{path.stem}_{counter}{path.suffix}")
            if not candidate.exists():
                return candidate
            counter += 1
