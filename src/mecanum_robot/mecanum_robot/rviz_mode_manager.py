"""Keep one mapping RViz window and select odom or map as its fixed frame."""

import os
import signal
import subprocess
import tempfile

import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class RvizModeManager(Node):
    def __init__(self):
        super().__init__("rviz_mode_manager")
        # Use odom while mapping is starting. In AMCL mode, map_server already
        # has the saved map before AMCL has an initial pose (and therefore
        # before map->odom exists), so RViz must use map to render that map.
        self.configs = {
            "odom": os.environ.get("MECANUM_RVIZ_MAPPING_ODOM_CONFIG")
            or os.environ.get("MECANUM_RVIZ_MAPPING_CONFIG"),
            "map": os.environ.get("MECANUM_RVIZ_MAPPING_MAP_CONFIG")
            or os.environ.get("MECANUM_RVIZ_MAPPING_CONFIG"),
            # map_server publishes a saved OccupancyGrid as a latched snapshot,
            # unlike SLAM which keeps refreshing it. MarkerArray map snapshots
            # persist until replaced, so both modes use the same map display.
            "map_static": os.environ.get("MECANUM_RVIZ_MAPPING_MAP_CONFIG")
            or os.environ.get("MECANUM_RVIZ_MAPPING_CONFIG"),
        }
        self.mode = "odom"
        self.process = None
        self.show_costmaps = False
        self.temp_config_path = None
        self.start_rviz(self.mode)
        mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.mode_sub = self.create_subscription(
            String, "/robot/rviz_frame_mode", self.on_frame_mode, mode_qos
        )
        self.costmap_sub = self.create_subscription(
            String, "/robot/rviz_costmap_visibility", self.on_costmap_visibility, mode_qos
        )

    def start_rviz(self, mode):
        config = self.configs.get(mode)
        if not config:
            self.get_logger().error("Thiếu cấu hình RViz mapping")
            return
        active_config = self.make_display_config(config, mode)
        self.process = subprocess.Popen(["rviz2", "-d", active_config], start_new_session=True)
        fixed_frame = "odom" if mode == "odom" else "map"
        self.get_logger().info(
            f"RViz mapping dùng một cửa sổ, Fixed Frame '{fixed_frame}', "
            f"costmap={'hiện' if self.show_costmaps else 'ẩn'}"
        )

    def make_display_config(self, source_path, mode):
        """Create the active-frame config; costmap clouds are gated by the controller."""
        if self.temp_config_path:
            try:
                os.unlink(self.temp_config_path)
            except FileNotFoundError:
                pass
            self.temp_config_path = None
        with open(source_path, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
        # RViz does not infer Global Options.Fixed Frame from the node mode.
        # The mapping profile is authored with `odom`, so copying it unchanged
        # left AMCL's saved-map markers in frame `map` waiting for map->odom
        # (and could show Global Status Error before AMCL initialized). Make
        # the active RViz config match the selected localization mode.
        fixed_frame = "odom" if mode == "odom" else "map"
        visualization = config.setdefault("Visualization Manager", {})
        global_options = visualization.setdefault("Global Options", {})
        global_options["Fixed Frame"] = fixed_frame
        # The native OccupancyGrid Map display has caused RViz render/global
        # status errors on this WSLg/Mesa setup. The marker snapshot is already
        # retained transient-local by the laptop controller, so use the same
        # renderer for SLAM and AMCL and avoid enabling the incompatible plugin.
        if mode == "map_static":
            for display in visualization.get("Displays", []):
                if display.get("Class") == "rviz_default_plugins/Map":
                    display["Enabled"] = False
                    display["Value"] = False
                    topic = display.setdefault("Topic", {})
                    topic["Value"] = "/map"
                    topic["Reliability Policy"] = "Reliable"
                    topic["Durability Policy"] = "Transient Local"
                    topic["History Policy"] = "Keep Last"
                    topic["Depth"] = 1
        handle = tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", suffix=".rviz", prefix="mecanum_rviz_", delete=False
        )
        with handle:
            yaml.safe_dump(config, handle, sort_keys=False, allow_unicode=True)
        self.temp_config_path = handle.name
        return handle.name

    def on_costmap_visibility(self, message):
        visible = message.data.strip().lower() == "show"
        if visible == self.show_costmaps:
            return
        self.show_costmaps = visible
        self.get_logger().info(
            f"Costmap {'hiện' if visible else 'ẩn'} trong RViz hiện tại; không khởi động lại RViz."
        )

    def on_frame_mode(self, message):
        mode = message.data.strip().lower()
        if mode not in self.configs or mode == self.mode:
            return
        self.stop_rviz()
        self.mode = mode
        self.start_rviz(mode)

    def stop_rviz(self):
        process = self.process
        self.process = None
        if process is None or process.poll() is not None:
            return
        for sig, timeout in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 1.0)):
            if process.poll() is not None:
                break
            try:
                os.killpg(process.pid, sig)
                process.wait(timeout=timeout)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                continue

    def destroy_node(self):
        self.stop_rviz()
        if self.temp_config_path:
            try:
                os.unlink(self.temp_config_path)
            except FileNotFoundError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RvizModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
