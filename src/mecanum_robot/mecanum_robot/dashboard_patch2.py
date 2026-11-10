"""Script chèn import yaml + hàm lưu/load lidar_nav2 vào dashboard.py"""
from pathlib import Path

DASHBOARD_PATH = Path("/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/mecanum_robot/dashboard.py")

def main():
    text = DASHBOARD_PATH.read_text(encoding="utf-8")

    # 1) Thêm import yaml nếu chưa có
    if "import yaml" not in text:
        text = text.replace("import os\n", "import os\nimport yaml\n", 1)

    # 2) Thêm hàm save_slam_nav2_config và load_slam_nav2_config vào cuối file
    new_methods = '''
    # ========================================================================
    # SLAM / Nav2 config save/load
    # ========================================================================
    def _slam_nav2_config_path(self) -> Path:
        return Path(__file__).resolve().parents[2] / "config" / "robot.yaml"

    def save_slam_nav2_config(self) -> None:
        """Ghi các tham số SLAM/Nav2 từ form vào config/robot.yaml."""
        path = self._slam_nav2_config_path()
        try:
            with open(path, "r", encoding="utf-8") as f:
                doc = yaml.safe_load(f) or {}
        except FileNotFoundError:
            doc = {}

        # Đảm bảo các block tồn tại
        doc.setdefault("slam_toolbox", {}).setdefault("ros__parameters", {})
        doc.setdefault("nav2_params", {}).setdefault("ros__parameters", {})

        slam = doc["slam_toolbox"]["ros__parameters"]
        nav2 = doc["nav2_params"]["ros__parameters"]

        slam["lidar_yaw_offset_deg"] = float(self.slam_fields["lidar_yaw_offset_deg"].value())
        slam["resolution"] = float(self.slam_fields["resolution"].value())
        slam["max_laser_distance"] = float(self.slam_fields["max_laser_distance"].value())
        slam["minimum_travel_distance"] = float(self.slam_fields["minimum_travel_distance"].value())
        slam["transform_tolerance"] = float(self.slam_fields["transform_tolerance"].value())

        nav2["planner_plugins"] = ["SmacPlanner2D"]
        nav2["inflation_radius"] = float(self.nav_fields["inflation_radius"].value())
        nav2["obstacle_range"] = float(self.nav_fields["obstacle_range"].value())
        nav2["raytrace_range"] = float(self.nav_fields["raytrace_range"].value())
        nav2["inscribed_radius"] = float(self.nav_fields["inscribed_radius"].value())
        nav2["circumscribed_radius"] = float(self.nav_fields["circumscribed_radius"].value())
        nav2["update_frequency"] = float(self.nav_fields["update_frequency"].value())
        nav2["publish_frequency"] = float(self.nav_fields["publish_frequency"].value())
        nav2["lethal_obstacle_threshold"] = int(self.nav_fields["lethal_obstacle_threshold"].value())

        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(doc, f, sort_keys=False, allow_unicode=True)

        self.statusBar().showMessage(f"Đã lưu SLAM/Nav2 vào {path}", 5000)

    def load_slam_nav2_config(self) -> None:
        """Đọc config/robot.yaml vào form SLAM/Nav2."""
        path = self._slam_nav2_config_path()
        try:
            with open(path, "r", encoding="utf-8") as f:
                doc = yaml.safe_load(f) or {}
        except FileNotFoundError:
            self.statusBar().showMessage("Không tìm thấy config/robot.yaml", 3000)
            return

        slam = doc.get("slam_toolbox", {}).get("ros__parameters", {})
        nav2 = doc.get("nav2_params", {}).get("ros__parameters", {})

        for key in ("lidar_yaw_offset_deg", "resolution", "max_laser_distance", "minimum_travel_distance", "transform_tolerance"):
            if key in slam and key in self.slam_fields:
                self.slam_fields[key].setValue(float(slam[key]))

        for key in ("inflation_radius", "obstacle_range", "raytrace_range", "inscribed_radius", "circumscribed_radius", "update_frequency", "publish_frequency", "lethal_obstacle_threshold"):
            if key in nav2 and key in self.nav_fields:
                self.nav_fields[key].setValue(float(nav2[key]))

        self.statusBar().showMessage("Đã nạp cấu hình SLAM/Nav2 từ robot.yaml", 3000)

'''

    # Chèn trước dòng cuối cùng của file (trước dòng trống cuối cùng nếu có)
    # Tìm dòng cuối cùng không rỗng
    lines = text.split("\n")
    # Tìm dòng cuối không rỗng
    last_non_empty = len(lines) - 1
    while last_non_empty >= 0 and lines[last_non_empty].strip() == "":
        last_non_empty -= 1

    # Chèn new_methods trước dòng cuối cùng không rỗng
    insert_pos = last_non_empty
    text = "\n".join(lines[:insert_pos]) + "\n" + new_methods + "\n" + "\n".join(lines[insert_pos:])

    # 3) Kết nối nút save/load với hàm
    if "self.btn_save_lidar_nav2.clicked.connect" not in text:
        text = text.replace(
            "self.btn_save_lidar_nav2 = btn_save",
            "self.btn_save_lidar_nav2 = btn_save\n        self.btn_save_lidar_nav2.clicked.connect(self.save_slam_nav2_config)\n        self.btn_load_lidar_nav2.clicked.connect(self.load_slam_nav2_config)"
        )

    DASHBOARD_PATH.write_text(text, encoding="utf-8")
    print("Đã chèn hàm save/load SLAM/Nav2 vào dashboard.py")

if __name__ == "__main__":
    main()