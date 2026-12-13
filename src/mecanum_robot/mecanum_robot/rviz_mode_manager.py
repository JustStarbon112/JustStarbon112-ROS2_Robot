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

from .dds_health import sanitized_dds_env
from .graphics import stable_graphics_env


# On WSLg/Mesa llvmpipe the native RViz Map shader is unsupported and the
# Navigation 2 panel is known to stall/segfault.  Keep exactly one costmap
# renderer (the MarkerArray mesh produced by costmap_visualizer) and remove
# duplicate Map/PointCloud layers that multiply scene-graph work.
LLVMPIPE_DISABLED_TOPICS = {
    "/global_costmap/costmap_visual",
    "/local_costmap/costmap_visual",
    "/global_costmap/visual_cloud",
    "/local_costmap/visual_cloud",
    "/map/visual_markers",
    # Debug-only heavy layers on llvmpipe.
    "/particle_cloud",
    "/robot/odom_path",
    "/robot/path",
}
MESH_TOPICS = {
    "/map/visual_mesh",
    "/global_costmap/visual_mesh",
    "/local_costmap/visual_mesh",
}
# Layer-isolation profiles (A–F in docs/reports/SAS_STATIC_COSTMAP_RVIZ_FIX.md).  The
# default `nav2` keeps the production view but hides dynamic/camera overlays
# that can otherwise be mistaken for the static inflation bands.
LAYER_PROFILE_ENV = "MECANUM_RVIZ_LAYER_PROFILE"
LAYER_PROFILES = ("static", "global", "local", "lidar", "camera", "nav2", "combined")
DYNAMIC_TOPICS = {
    "/perception/new_obstacles_markers",
    "/map_3d/visual_mesh",
    "/scene/markers",
}
_PROFILE_ENABLED = {
    "static": {"/map/visual_mesh", "/global_costmap/visual_mesh"},
    "global": {"/map/visual_mesh", "/global_costmap/visual_mesh"},
    "local": {"/map/visual_mesh", "/local_costmap/visual_mesh"},
    "lidar": {"/map/visual_mesh", "/scan/visual"},
    "camera": {"/map/visual_mesh", "/map_3d/visual_mesh"},
    "nav2": {"/map/visual_mesh", "/global_costmap/visual_mesh",
             "/local_costmap/visual_mesh", "/scan/visual"},
    "combined": MESH_TOPICS | DYNAMIC_TOPICS | {"/scan/visual"},
}


def apply_layer_profile(visualization, profile=None):
    """Enable exactly the topic group selected by ``MECANUM_RVIZ_LAYER_PROFILE``.

    ``nav2`` is the safe default: static map + global/local costmaps + scan;
    dynamic new-obstacle and camera/3D layers are opt-in.  This prevents a red
    dynamic marker from being misread as static inflation while keeping every
    valid layer available in the ``combined`` profile.
    """
    profile = (profile or os.environ.get(LAYER_PROFILE_ENV, "nav2")).strip().lower()
    if profile not in LAYER_PROFILES:
        profile = "nav2"
    enabled = _PROFILE_ENABLED[profile]
    for display in visualization.get("Displays", []):
        topic = (display.get("Topic") or {}).get("Value")
        if topic not in _PROFILE_ENABLED["combined"]:
            continue
        # Do not resurrect a plugin that _sanitize_displays disabled for
        # llvmpipe (native Map/cloud layers are not in the profile set).
        value = topic in enabled
        display["Enabled"] = value
        display["Value"] = value
    return profile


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
        # RViz là tiến trình C++: nếu kế thừa FASTRTPS_DEFAULT_PROFILES_FILE trỏ
        # file đã mất, eProsima in `[XMLPARSER Error] realpath failed ...`.
        # Truyền env đã kiểm tra để lỗi đó không tái diễn trên WSLg.
        rviz_env = sanitized_dds_env(
            os.environ.get("ROS_DISCOVERY_SERVER", "10.200.0.1:11812"),
            os.environ,
        )
        self.process = subprocess.Popen(
            ["rviz2", "-d", active_config], env=rviz_env, start_new_session=True
        )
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
        RvizModeManager._sanitize_displays(config, visualization, global_options)
        # The native OccupancyGrid Map display has caused RViz render/global
        # status errors on this WSLg/Mesa setup. The marker snapshot is already
        # retained transient-local by the laptop controller, so use the same
        # renderer for SLAM and AMCL and avoid enabling the incompatible plugin.
        profile = os.environ.get(LAYER_PROFILE_ENV, "nav2").strip().lower()
        show_3d = profile in ("combined", "camera")
        if (mode == "map" or os.environ.get("MECANUM_NAV_MAP_3D", "0") != "1") and not show_3d:
            # Khi SLAM chỉ hiện map xám + tia quét đỏ (người dùng 2026-11-20); ADR-048: lớp 3D đã lưu (màu cam) mặc định tắt cả AMCL/Nav2.
            # Profile camera/combined is an explicit opt-in for layer audits.
            for display in visualization.get("Displays", []):
                if (display.get("Topic") or {}).get("Value") == "/map_3d/visual_mesh":
                    display["Enabled"] = False
                    display["Value"] = False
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

    @staticmethod
    def _sanitize_displays(config, visualization, global_options):
        """Remove WSLg-unsafe panels and duplicate costmap renderers.

        This also protects against an old per-run RViz config or a user-edited
        config that still enables the native Map/PointCloud layers.  The
        dashboard's costmap show/hide button continues to control the single
        MarkerArray mesh layer.
        """
        panels = config.get("Panels")
        if isinstance(panels, list) and os.environ.get("MECANUM_RVIZ_NO_NAV2_PANEL", "0") == "1":
            config["Panels"] = [
                panel for panel in panels
                if (panel or {}).get("Class") != "nav2_rviz_plugins/Navigation 2"
            ]
        software = bool(stable_graphics_env())
        for display in visualization.get("Displays", []):
            topic = (display.get("Topic") or {}).get("Value")
            # The long green global-plan line is intentionally opt-in now.
            # ADR-146: raw /odom arrow (frame odom) drifts ahead of the robot
            # after AMCL corrects map->odom and was mistaken for a path.
            if display.get("Class") == "rviz_default_plugins/Odometry" and topic == "/odom":
                display["Enabled"] = False
                display["Value"] = False
                continue
            if topic == "/plan_visual":
                display["Enabled"] = False
                display["Value"] = False
                continue
            if not software:
                continue
            if topic in LLVMPIPE_DISABLED_TOPICS:
                display["Enabled"] = False
                display["Value"] = False
            elif topic in MESH_TOPICS:
                display["Enabled"] = True
                display["Value"] = True
        if software:
            try:
                current = int(global_options.get("Frame Rate", 10))
            except (TypeError, ValueError):
                current = 10
            global_options["Frame Rate"] = min(current, 5)
        RvizModeManager._apply_layer_profile(visualization)

    @staticmethod
    def _apply_layer_profile(visualization):
        apply_layer_profile(visualization)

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
