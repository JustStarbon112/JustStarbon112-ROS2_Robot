"""Script tự động chèn tab SLAM/Nav2 vào dashboard.py"""
from pathlib import Path

DASHBOARD_PATH = Path("/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/mecanum_robot/dashboard.py")

CODE = '''
    def build_slam_nav2(self) -> QWidget:
        """Tab cấu hình SLAM (slam_toolbox) và Nav2 costmap.

        Giá trị mặc định là hệ số đã đo trên robot mecanum này;
        người dùng có thể chỉnh rồi bấm Lưu để ghi vào
        config/robot.yaml.
        """
        content = QWidget()
        layout = QVBoxLayout(content)

        # ---------------- SLAM Toolbox ----------------
        slam_box = QGroupBox("SLAM Toolbox (slam_toolbox)")
        slam_layout = QGridLayout(slam_box)
        slam_layout.setColumnStretch(2, 1)

        slam_fields: Dict[str, QDoubleSpinBox] = {}
        slam_params = (
            ("resolution", "Độ phân giải bản đồ (m/pixel)", 0.05, 0.01, 0.5, " m", 3),
            ("max_laser_distance", "Khoảng cách lidar tối đa dùng (m)", 8.0, 1.0, 20.0, " m", 1),
            ("minimum_travel_distance", "Khoảng cách robot di chuyển mới cập nhật bản đồ (m)", 0.1, 0.01, 1.0, " m", 3),
            ("transform_tolerance", "Dung sai TF giữa các frame (s)", 0.5, 0.01, 5.0, " s", 3),
        )
        for row, (key, label, default, mn, mx, suffix, dec) in enumerate(slam_params):
            slam_layout.addWidget(QLabel(f"<b>{label}</b>"), row, 0)
            field = QDoubleSpinBox()
            field.setRange(mn, mx)
            field.setDecimals(dec)
            field.setValue(default)
            field.setSuffix(suffix)
            field.setKeyboardTracking(False)
            slam_fields[key] = field
            slam_layout.addWidget(field, row, 1)
            slam_layout.addWidget(QLabel(f"mặc định: {default}{suffix}"), row, 2)

        slam_layout.addWidget(
            QLabel(
                "<b>Giải thích:</b> <br>"
                "• <b>Resolution:</b> nhỏ hơn = bản đồ chi tiết hơn nhưng tốn bộ nhớ hơn.<br>"
                "• <b>Max laser distance:</b> cắt bớt quét quá xa để tránh nhiễu xa.<br>"
                "• <b>Min travel distance:</b> robot phải di chuyển ít nhất khoảng này mới cập nhật bản đồ.<br>"
                "• <b>Transform tolerance:</b> cho phép TF chậm hơn một chút trước khi bị coi là lỗi."
            ),
            len(slam_params), 0, 1, 3,
        )
        layout.addWidget(slam_box)

        # ---------------- Nav2 / Costmap ----------------
        nav_box = QGroupBox("Nav2 / Costmap (tránh vật cản & bản đồ chi phí)")
        nav_layout = QGridLayout(nav_box)
        nav_layout.setColumnStretch(2, 1)

        nav_fields: Dict[str, QDoubleSpinBox] = {}
        nav_params = (
            ("inflation_radius", "Bán kính vùng cản xung quanh vật cản (m)", 0.35, 0.1, 1.0, " m", 2),
            ("obstacle_range", "Khoảng cách tối đa lidar coi là cản trở (m)", 3.0, 1.0, 10.0, " m", 1),
            ("raytrace_range", "Khoảng cách tối đa lidar coi là không trống (m)", 4.0, 1.0, 10.0, " m", 1),
            ("inscribed_radius", "Bán kính robot (m)", 0.20, 0.05, 0.5, " m", 2),
            ("circumscribed_radius", "Bán kính bao toàn bộ robot (m)", 0.30, 0.05, 1.0, " m", 2),
            ("update_frequency", "Tần suất cập nhật bản đồ cản (Hz)", 5.0, 1.0, 20.0, " Hz", 1),
            ("publish_frequency", "Tần suất xuất bản bản đồ (Hz)", 2.0, 0.5, 10.0, " Hz", 1),
            ("lethal_obstacle_threshold", "Giá trị tối đa cho vật cản tuyệt đối (0–255)", 100, 1, 255, "", 0),
        )
        for row, (key, label, default, mn, mx, suffix, dec) in enumerate(nav_params):
            nav_layout.addWidget(QLabel(f"<b>{label}</b>"), row, 0)
            field = QDoubleSpinBox()
            field.setRange(mn, mx)
            field.setDecimals(dec)
            field.setValue(default)
            field.setSuffix(suffix)
            field.setKeyboardTracking(False)
            nav_fields[key] = field
            nav_layout.addWidget(field, row, 1)
            nav_layout.addWidget(QLabel(f"mặc định: {default}{suffix}"), row, 2)

        nav_layout.addWidget(
            QLabel(
                "<b>Giải thích:</b> <br>"
                "• <b>Inflation radius:</b> bán kính vùng cản xung quanh vật cản – càng lớn robot càng tránh xa.<br>"
                "• <b>Obstacle range:</b> khoảng cách tối đa lidar coi là có vật cản.<br>"
                "• <b>Raytrace range:</b> khoảng cách xa nhất lidar coi là không trống (để xóa bóng điên).<br>"
                "• <b>Inscribed radius:</b> bán kính robot (khoảng cách từ tâm đến bánh xe).<br>"
                "• <b>Circumscribed radius:</b> bán kính bao toàn bộ robot (kể cả phần nhören ra ngoài).<br>"
                "• <b>Update / publish frequency:</b> tần suất cập nhật và xuất bản bản đồ cản.<br>"
                "• <b>Lethal obstacle threshold:</b> giá trị tối đa (255 = cản tuyệt đối)."
            ),
            len(nav_params), 0, 1, 3,
        )
        layout.addWidget(nav_box)

        # ---------------- Nút lưu / nạp lại ----------------
        btn_box = QHBoxLayout()
        btn_save = QPushButton("Lưu tham số SLAM/Nav2 vào config/robot.yaml")
        btn_save.setStyleSheet("font-weight:700; background:#1565c0; color:white")
        btn_save.setMinimumHeight(40)
        btn_load = QPushButton("Nạp lại từ file config/robot.yaml")
        btn_load.setMinimumHeight(40)
        btn_box.addWidget(btn_save)
        btn_box.addWidget(btn_load)
        btn_box.addStretch()
        layout.addLayout(btn_box)

        self.slam_fields = slam_fields
        self.nav_fields = nav_fields
        self.btn_save_lidar_nav2 = btn_save
        self.btn_load_lidar_nav2 = btn_load

        layout.addStretch()

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(content)
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.addWidget(scroll)
        return page

'''

def main():
    path = DASHBOARD_PATH
    text = path.read_text(encoding="utf-8")

    # 1) Thêm import QComboBox nếu chưa có
    qt_import_block = text.split("from PyQt5.QtWidgets import (", 1)[1].split(")", 1)[0]
    if "QComboBox" not in qt_import_block:
        text = text.replace("from PyQt5.QtWidgets import (", "from PyQt5.QtWidgets import (\n    QComboBox,")

    # 2) Chèn hàm build_slam_nav2 trước build_calibration
    if "def build_slam_nav2" not in text:
        marker = "    def build_calibration(self) -> QWidget:\n"
        assert marker in text, "Không tìm thấy build_calibration"
        text = text.replace(marker, CODE + "\n" + marker)

    # 3) Thêm tab vào __init__ (sau build_calibration)
    marker2 = '        self.tabs.addTab(self.build_calibration(), "Hiệu chuẩn bánh")\n'
    assert marker2 in text, "Không tìm thấy dòng addTab calibration"
    text = text.replace(
        marker2,
        marker2 + '        self.tabs.addTab(self.build_slam_nav2(), "SLAM & Nav2")\n'
    )

    path.write_text(text, encoding="utf-8")
    print("Đã chèn build_slam_nav2 vào dashboard.py")

if __name__ == "__main__":
    main()