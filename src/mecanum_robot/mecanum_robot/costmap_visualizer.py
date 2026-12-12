"""Vẽ costmap Nav2 trong RViz bằng lưới tam giác tô màu khi RViz chạy llvmpipe (ADR-023).

Display Map của RViz (texture mịn) không chạy trên llvmpipe (shader bảng màu ``indexed_8bit_image`` lỗi link).
Node này dựng costmap thành ``visualization_msgs/Marker`` TRIANGLE_LIST — vật liệu màu đỉnh thường, chạy trên
llvmpipe, cho mảng màu liền mạch theo palette SAS Pre-Nav (ADR-124): free trắng,
inflation hồng nhạt, inscribed cyan nhạt, lethal tím đậm; fallback RViz bằng env
``MECANUM_COSTMAP_PALETTE=rviz``.

Chạy RIÊNG khỏi ``robot_controller`` (node điều khiển motor) để việc dựng lưới không chiếm executor điều khiển.
Chỉ hoạt động khi ``costmap_render_mode`` = ``mesh`` (mặc định ``auto`` trên llvmpipe). Global costmap là map tĩnh
⇒ chỉ dựng lại khi dữ liệu đổi; hiện/ẩn theo ``/robot/rviz_costmap_visibility`` như các lớp cũ.
"""
from __future__ import annotations

import time
import zlib

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .costmap_palette import (
    costmap_mesh_arrays,
    costmap_render_mode,
    new_obstacle_halo_mask,
    new_obstacle_mask,
)
from .costmap_texture import (
    estimate_costmap_radii,
    display_inflate_levels,
    render_costmap_lut_texture,
    write_textured_quad,
)
from .graphics import stable_graphics_env
from .qos import MAP_VISUAL_QOS, STATE_QOS

STALE_AFTER_S = 2.5
# Thứ tự lớp theo z, cách nhau nhiều cm: marker texture (màu 0 ⇒ lượt vẽ trong suốt) cách mặt map đục chỉ 2 mm thì
# độ phân giải depth buffer không phân biệt được ⇒ map che mất costmap (kiểm trên RViz llvmpipe 2026-11-16).
# map 0.003 < global 0.02 < ô cục bộ 0.035 < vật cản mới 0.045.
LAYERS = {
    # tên: (topic costmap, topic marker, hệ số alpha, z)
    "global": ("/global_costmap/costmap", "/global_costmap/visual_mesh", 1.0, 0.020),
    "local": ("/local_costmap/costmap", "/local_costmap/visual_mesh", 0.8, 0.045),
}


def grid_signature(msg: OccupancyGrid) -> tuple:
    """Dấu vân tay rẻ của lưới (kích thước, origin, CRC dữ liệu) — chỉ dựng lại khi đổi."""
    info, origin = msg.info, msg.info.origin
    data = np.asarray(msg.data, dtype=np.int8).tobytes()
    return (msg.header.frame_id, info.width, info.height, round(info.resolution, 6),
            round(origin.position.x, 4), round(origin.position.y, 4),
            round(origin.orientation.z, 5), round(origin.orientation.w, 5), zlib.crc32(data))


def _yaw(msg: OccupancyGrid) -> float:
    q = msg.info.origin.orientation
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def local_view_crop(msg: OccupancyGrid, view_m: float):
    """Ô (cột0, hàng0, cột1, hàng1) của cửa sổ ``view_m`` × ``view_m`` quanh tâm costmap rolling (= robot)."""
    info = msg.info
    half = max(1, int(round(view_m / (2.0 * info.resolution))))
    cx, cy = info.width // 2, info.height // 2
    return (cx - half, cy - half, cx + half, cy + half)


def mesh_marker(msg: OccupancyGrid, ns: str, alpha: float, z: float, cell_m: float = 0.0,
                palette: str = "rviz", crop=None) -> Marker:
    """Marker TRIANGLE_LIST cho một OccupancyGrid (stamp 0 ⇒ RViz dùng TF mới nhất, không lỗi extrapolation).

    ADR-091: mặc định ``rviz`` để RViz khớp tool chỉnh bản đồ; ``demo`` chỉ còn opt-in.
    """
    info = msg.info
    xyz, rgba = costmap_mesh_arrays(msg.data, int(info.width), int(info.height), float(info.resolution),
                                    float(info.origin.position.x), float(info.origin.position.y), _yaw(msg),
                                    z=z, alpha=alpha, cell_m=cell_m, palette=palette, crop=crop)
    marker = Marker()
    marker.header.frame_id = msg.header.frame_id or "map"
    marker.ns = ns
    marker.id = 0
    marker.type = Marker.TRIANGLE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
    marker.color.a = 1.0
    marker.frame_locked = True
    marker.points = [Point(x=x, y=y, z=zz) for x, y, zz in xyz.tolist()]
    marker.colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in rgba.tolist()]
    return marker


def window_marker(msg: OccupancyGrid, view_m: float, z: float = 0.035) -> Marker:
    """Ô nền sáng (trắng α 0.18) đánh dấu vùng costmap cục bộ quanh robot — như ô sáng trong ảnh mẫu Nav2."""
    info = msg.info
    yaw = _yaw(msg)
    hx, hy = info.width * info.resolution / 2.0, info.height * info.resolution / 2.0
    marker = Marker()
    marker.header.frame_id = msg.header.frame_id or "odom"
    marker.ns = "local_window"
    marker.id = 0
    marker.type = Marker.CUBE
    marker.action = Marker.ADD
    marker.pose.position.x = info.origin.position.x + np.cos(yaw) * hx - np.sin(yaw) * hy
    marker.pose.position.y = info.origin.position.y + np.sin(yaw) * hx + np.cos(yaw) * hy
    marker.pose.position.z = z
    marker.pose.orientation = info.origin.orientation
    marker.scale.x = marker.scale.y = float(view_m)
    marker.scale.z = 0.001
    marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.18)
    marker.frame_locked = True
    return marker


# Dynamic accent is visualization-only; it never changes the costmap values.
# Solid #D83D62, soft observed halo #E85B83.
NEW_OBSTACLE_RGBA = (216 / 255.0, 61 / 255.0, 98 / 255.0, 0.95)
NEW_OBSTACLE_HALO_RGBA = (232 / 255.0, 91 / 255.0, 131 / 255.0, 0.34)


def _origin(msg: OccupancyGrid) -> tuple[float, float, float]:
    return float(msg.info.origin.position.x), float(msg.info.origin.position.y), _yaw(msg)


def lift_path_z(msg: Path, z: float = 0.06) -> Path:
    """Copy a real Nav2 Path and raise its z so the opaque 2D map cannot hide it.

    This is visualization-only: topic, frame, stamp, poses and orientations are
    copied unchanged.  No planner/controller data is modified.
    """
    import copy

    out = Path()
    out.header = msg.header
    out.poses = copy.deepcopy(msg.poses)
    for pose in out.poses:
        pose.pose.position.z = float(z)
    return out


def new_obstacles_marker(local: OccupancyGrid, global_grid: OccupancyGrid | None, map_from_local, view_m: float,
                         z: float = 0.045, halo_m: float = 0.34) -> Marker:
    """Vẽ vật cản MỚI + halo quan sát được, chỉ từ costmap local thật.

    Static cells already present in the global costmap are removed by
    :func:`new_obstacle_mask`.  The halo is computed from local inflation cells
    around those new seeds; it does not change the Nav2 costmap or invent a
    radius.  Missing global costmap/TF ⇒ empty marker (never guess).
    """
    info = local.info
    width, height = int(info.width), int(info.height)
    levels = np.asarray(local.data, dtype=np.int16).reshape(height, width)
    seed = np.zeros((height, width), dtype=bool)
    if global_grid is not None and map_from_local is not None and global_grid.info.width > 0:
        g = global_grid.info
        glevels = np.asarray(global_grid.data, dtype=np.int16).reshape(int(g.height), int(g.width))
        seed = new_obstacle_mask(levels, float(info.resolution), _origin(local), map_from_local,
                                 glevels, float(g.resolution), _origin(global_grid))
    halo = new_obstacle_halo_mask(levels, float(info.resolution), seed, halo_m)
    crop = local_view_crop(local, view_m)
    ox, oy, yaw = _origin(local)
    xyz_h, rgba_h = costmap_mesh_arrays(
        np.where(halo, 1, 0).ravel(), width, height, float(info.resolution), ox, oy, yaw,
        z=z, cell_m=0.0, crop=crop, solid_rgba=NEW_OBSTACLE_HALO_RGBA,
    )
    xyz_s, rgba_s = costmap_mesh_arrays(
        np.where(seed, 100, 0).ravel(), width, height, float(info.resolution), ox, oy, yaw,
        z=z + 0.001, cell_m=0.0, crop=crop, solid_rgba=NEW_OBSTACLE_RGBA,
    )
    if len(xyz_h):
        xyz = np.concatenate((xyz_h, xyz_s), axis=0) if len(xyz_s) else xyz_h
        rgba = np.concatenate((rgba_h, rgba_s), axis=0) if len(rgba_s) else rgba_h
    else:
        xyz, rgba = xyz_s, rgba_s
    marker = Marker()
    marker.header.frame_id = local.header.frame_id or "odom"
    marker.ns = "local_costmap"
    marker.id = 0
    marker.type = Marker.TRIANGLE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
    marker.color.a = 1.0
    marker.frame_locked = True
    marker.points = [Point(x=x, y=y, z=zz) for x, y, zz in xyz.tolist()]
    marker.colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in rgba.tolist()]
    return marker


def nav2_radii(default=(0.14, 0.30)) -> tuple[float, float]:
    """(bán kính inscribed, inflation_radius) từ nav2_params.yaml của package — để texture vẽ đúng vùng Nav2 dùng."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        from pathlib import Path
        params = yaml.safe_load((Path(get_package_share_directory("mecanum_robot")) / "config" / "nav2_params.yaml").read_text())
        glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
        pts = np.abs(np.asarray(yaml.safe_load(glob["footprint"]), dtype=float))
        return float(min(pts[:, 0].max(), pts[:, 1].max())), float(glob["inflation_layer"]["inflation_radius"])
    except Exception:  # noqa: BLE001 — thiếu file/khóa ⇒ giá trị ADR-025
        return default


def active_profile_radii(default: tuple[float, float] = (0.14, 0.30)) -> tuple[float, float]:
    """Fallback khi costmap chưa có dữ liệu: đọc profile tool chỉnh bản đồ đang dùng."""
    try:
        import yaml
        from .nav2_virtual import preferred_costmap_profile_path
        path = preferred_costmap_profile_path()
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        presets = data.get("presets") or {}
        name = data.get("preset_selected") or "Custom"
        preset = presets.get(name) or presets.get("Custom") or {}
        if not preset:
            return float(default[0]), float(default[1])
        return (
            float(preset.get("inscribed_radius_m", data.get("inscribed_radius_m", default[0]))),
            float(preset.get("inflation_radius_m", default[1])),
        )
    except Exception:  # noqa: BLE001 — profile lỗi/missing ⇒ giữ YAML gốc
        return float(default[0]), float(default[1])


def texture_marker(msg: OccupancyGrid, inscribed_m: float, inflation_m: float, scale: int = 4,
                   z: float = 0.02) -> Marker:
    """Global costmap dạng texture mịn (MESH_RESOURCE + PNG) — ADR-026.

    Màu marker = 0 (r = g = b = a = 0): RViz chỉ hiện đúng màu texture. Kiểm trên RViz llvmpipe: màu marker 1 làm màu
    hiện ra = 128 + gốc/2 (nhạt), màu 0 ⇒ khớp chính xác.
    """
    info = msg.info
    levels = np.asarray(msg.data, dtype=np.int16).reshape(int(info.height), int(info.width))
    # Use the same per-cell cost LUT as the SAS Pre-Nav preview, so RViz and
    # the editor show the same free/inflation/inscribed/lethal colors.
    # ADR-138: dải màu cũng hiện ở vùng CHƯA BIẾT sát tường bao (chỉ hiển thị; costmap Nav2 gốc không đổi).
    from .costmap_palette import sas_inflation_params
    radius, scaling, inscribed = sas_inflation_params()
    levels = display_inflate_levels(levels, float(info.resolution), radius, scaling, inscribed)
    rgb = render_costmap_lut_texture(levels, scale=scale)
    dae = write_textured_quad(rgb, info.width * info.resolution, info.height * info.resolution, prefix="global")
    marker = Marker()
    marker.header.frame_id = msg.header.frame_id or "map"
    marker.ns = "global_costmap"
    marker.id = 0
    marker.type = Marker.MESH_RESOURCE
    marker.action = Marker.ADD
    marker.mesh_resource = f"file://{dae}"
    marker.mesh_use_embedded_materials = True
    marker.pose.position.x = float(info.origin.position.x)
    marker.pose.position.y = float(info.origin.position.y)
    marker.pose.position.z = z
    marker.pose.orientation = info.origin.orientation
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
    marker.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.0)
    marker.frame_locked = True
    return marker


MAP_FREE_RGBA = (232 / 255.0, 232 / 255.0, 232 / 255.0, 1.0)
MAP_OCC_RGBA = (40 / 255.0, 40 / 255.0, 40 / 255.0, 1.0)


def map_mesh_marker(msg: OccupancyGrid, z: float = 0.003) -> Marker:
    """Nền map trơn một màu (trống xám sáng, vật cản xám đậm, chưa biết bỏ) — thay lưới caro CUBE_LIST (ADR-026)."""
    info = msg.info
    w, h, res = int(info.width), int(info.height), float(info.resolution)
    levels = np.asarray(msg.data, dtype=np.int16)
    ox, oy, yaw = _origin(msg)
    parts = []
    for mask, rgba in (((levels >= 0) & (levels < 65), MAP_FREE_RGBA), (levels >= 65, MAP_OCC_RGBA)):
        parts.append(costmap_mesh_arrays(np.where(mask, 100, 0), w, h, res, ox, oy, yaw, z=z, cell_m=0.0,
                                         solid_rgba=rgba))
    xyz = np.concatenate([p[0] for p in parts])
    rgba = np.concatenate([p[1] for p in parts])
    marker = Marker()
    marker.header.frame_id = msg.header.frame_id or "map"
    marker.ns = "map"
    marker.id = 0
    marker.type = Marker.TRIANGLE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
    marker.color.a = 1.0
    marker.frame_locked = True
    marker.points = [Point(x=x, y=y, z=zz) for x, y, zz in xyz.tolist()]
    marker.colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in rgba.tolist()]
    return marker


OBSTACLE_3D_RGBA = (1.0, 0.62, 0.0, 0.8)    # hổ phách: vật cản chỉ camera 3D thấy (mặt bàn, vật thấp) — ADR-029
OBSTACLE_3D_Z = 0.03                          # trên global costmap (0.02), dưới ô cục bộ (0.035)


def obstacles_3d_marker(msg: OccupancyGrid, z: float = OBSTACLE_3D_Z) -> Marker | None:
    """Lớp "vật cản 3D" (OctoMap chiếu 2D, ``/map_3d_obstacles``) trên bản đồ 2D; None khi không có ô nào."""
    info = msg.info
    w, h = int(info.width), int(info.height)
    if w == 0 or h == 0:
        return None
    occ = np.asarray(msg.data, dtype=np.int16) >= 50
    if not occ.any():
        return None
    ox, oy, yaw = _origin(msg)
    xyz, rgba = costmap_mesh_arrays(np.where(occ, 100, 0), w, h, float(info.resolution), ox, oy, yaw, z=z,
                                    cell_m=0.0, solid_rgba=OBSTACLE_3D_RGBA)
    marker = Marker()
    marker.header.frame_id = msg.header.frame_id or "map"
    marker.ns = "obstacles_3d"
    marker.id = 0
    marker.type = Marker.TRIANGLE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
    marker.color.a = 1.0
    marker.frame_locked = True
    marker.points = [Point(x=x, y=y, z=zz) for x, y, zz in xyz.tolist()]
    marker.colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in rgba.tolist()]
    return marker


def delete_all_marker() -> Marker:
    marker = Marker()
    marker.action = Marker.DELETEALL
    return marker


class CostmapVisualizer(Node):
    def __init__(self):
        super().__init__("costmap_visualizer")
        self.declare_parameter("costmap_render", "auto")
        # Hiển thị đúng cửa sổ local costmap thật (Nav2 đang dùng 6 × 6 m).
        # Vẫn có thể thu gọn bằng tham số khi cần, nhưng mặc định không cắt 2 m.
        self.declare_parameter("local_view_m", 6.0)
        self.local_view_m = float(self.get_parameter("local_view_m").value)
        # new_obstacles: chỉ vẽ vật cản mới (cục bộ ≥ 99 mà toàn cục < 99) — không vẽ lại tường đã có trong map;
        # full: vẽ toàn bộ costmap cục bộ trong ô (để so sánh).
        self.declare_parameter("local_mode", "new_obstacles")
        # texture (mặc định, mịn như ảnh mẫu Nav2) | mesh (hình chữ nhật theo ô)
        self.declare_parameter("global_style", "texture")
        self.global_style = str(self.get_parameter("global_style").value).strip().lower()
        self.inscribed_m, self.inflation_m = active_profile_radii(nav2_radii())
        self.local_mode = str(self.get_parameter("local_mode").value).strip().lower()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.mode = costmap_render_mode(str(self.get_parameter("costmap_render").value), bool(stable_graphics_env()))
        self.visible = False
        self._visibility_warned = False
        self.latest: dict[str, OccupancyGrid] = {}
        self.received: dict[str, float] = {}
        self.signature: dict[str, tuple | None] = {name: None for name in LAYERS}
        self.pubs = {name: self.create_publisher(MarkerArray, spec[1], MAP_VISUAL_QOS)
                     for name, spec in LAYERS.items()}
        # RViz Path displays have no z-offset property.  The opaque map/costmap
        # meshes sit at z > 0, so a raw /plan at z=0 is hidden.  Republish the
        # real paths on distinct *visual* topics with only z raised.
        self.plan_visual_pub = self.create_publisher(Path, "/plan_visual", STATE_QOS)
        self.local_plan_visual_pub = self.create_publisher(Path, "/transformed_global_plan_visual", STATE_QOS)
        self.plan_visual_seen = 0.0
        self.local_plan_visual_seen = 0.0
        self.plan_visual_frame = "map"
        self.local_plan_visual_frame = "odom"
        self.create_subscription(Path, "/plan", self.on_plan_for_visual, STATE_QOS)
        self.create_subscription(Path, "/transformed_global_plan", self.on_local_plan_for_visual, STATE_QOS)
        # Cửa sổ RViz 3D nhìn nghiêng: vật liệu texture bị ánh sáng RViz làm tối (đo: cyan còn ~0.6), còn TRIANGLE_LIST
        # không chịu ánh sáng ⇒ bản lưới tam giác cùng bảng màu cho 3D; chỉ dựng khi có cửa sổ 3D đăng ký.
        self.global_3d_pub = self.create_publisher(MarkerArray, "/global_costmap/visual_mesh_3d", MAP_VISUAL_QOS)
        self.global_3d_signature = None
        for name, spec in LAYERS.items():
            self.create_subscription(OccupancyGrid, spec[0],
                                     lambda msg, layer=name: self.on_costmap(layer, msg), STATE_QOS)
        visibility_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                    reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot/rviz_costmap_visibility", self.on_visibility, visibility_qos)
        self.create_timer(0.5, self.expire_stale)
        # Nền map trơn (thay lưới caro /map/visual_markers) — dựng tối đa 1 lần / 2 s khi SLAM đang mở rộng map.
        self.map_pub = self.create_publisher(MarkerArray, "/map/visual_mesh", MAP_VISUAL_QOS)
        self.map_signature = None
        self.map_last_build = 0.0
        self.latest_map = None
        map_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_timer(1.0, self.flush_map)
        # ADR-029: lớp vật cản 3D trên bản đồ 2D. Nguồn: octomap khi SLAM (VOLATILE) hoặc map_server `<map>_3d.yaml` khi
        # AMCL + Nav2 (TRANSIENT_LOCAL, phát một lần) ⇒ hai subscription, cùng callback. Không có dữ liệu ⇒ không vẽ.
        self.obst3d_pub = self.create_publisher(MarkerArray, "/map_3d/visual_mesh", MAP_VISUAL_QOS)
        self.obst3d_latest = None
        self.obst3d_signature = None
        self.obst3d_last_build = 0.0
        for durability in (DurabilityPolicy.TRANSIENT_LOCAL, DurabilityPolicy.VOLATILE):
            self.create_subscription(OccupancyGrid, "/map_3d_obstacles", self.on_obstacles_3d,
                                     QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                                reliability=ReliabilityPolicy.RELIABLE, durability=durability))
        self.create_timer(1.0, self.flush_obstacles_3d)
        self.get_logger().info(
            f"Costmap RViz (llvmpipe): global {'texture mịn' if self.global_style == 'texture' else 'lưới tam giác'}, "
            f"local chỉ vật cản mới, nền map trơn" if self.mode == "mesh"
            else f"Costmap RViz chế độ '{self.mode}' — global dùng grid, local accent vẫn bật")

    def _refresh_radii(self, msg: OccupancyGrid) -> None:
        """Bán kính texture bám theo lưới costmap runtime, không phải YAML gốc."""
        fallback = active_profile_radii(nav2_radii())
        levels = np.asarray(msg.data, dtype=np.int16).reshape(int(msg.info.height), int(msg.info.width))
        self.inscribed_m, self.inflation_m = estimate_costmap_radii(
            levels, float(msg.info.resolution), fallback
        )

    def on_plan_for_visual(self, msg: Path) -> None:
        self.plan_visual_seen = time.monotonic()
        self.plan_visual_frame = msg.header.frame_id or "map"
        if self.plan_visual_pub.get_subscription_count() > 0:
            self.plan_visual_pub.publish(lift_path_z(msg))

    def on_local_plan_for_visual(self, msg: Path) -> None:
        self.local_plan_visual_seen = time.monotonic()
        self.local_plan_visual_frame = msg.header.frame_id or "odom"
        if self.local_plan_visual_pub.get_subscription_count() > 0:
            self.local_plan_visual_pub.publish(lift_path_z(msg))

    def _clear_stale_paths(self, now: float) -> None:
        # `/plan` is a one-shot planner output: keep it until the next goal.
        # MPPI's transformed plan is published every control cycle, so its
        # visual copy can safely expire when the controller stops.
        for seen_attr, frame_attr, pub in (
            ("local_plan_visual_seen", "local_plan_visual_frame", self.local_plan_visual_pub),
        ):
            seen = float(getattr(self, seen_attr))
            if seen <= 0.0 or now - seen < STALE_AFTER_S:
                continue
            if pub.get_subscription_count() > 0:
                empty = Path()
                empty.header.frame_id = str(getattr(self, frame_attr))
                empty.header.stamp = self.get_clock().now().to_msg()
                pub.publish(empty)
            setattr(self, seen_attr, 0.0)

    def _local_signature(self, msg: OccupancyGrid) -> tuple:
        """Cache key must include global map + TF, not only the local rolling grid."""
        global_msg = self.latest.get("global")
        global_sig = grid_signature(global_msg) if global_msg is not None else None
        return (
            grid_signature(msg),
            global_sig,
            self.map_from(msg.header.frame_id or "odom"),
            self.local_mode,
            round(float(self.local_view_m), 3),
            round(float(self.inflation_m), 4),
        )

    def on_costmap(self, layer: str, msg: OccupancyGrid) -> None:
        self.latest[layer] = msg
        self.received[layer] = time.monotonic()
        self._visibility_warned = False
        if layer == "global" and self.global_style == "texture":
            self._refresh_radii(msg)
        if self.visible and (layer == "local" or self.mode == "mesh"):
            self.publish_layer(layer)
        # A late global layer/TF changes the new-obstacle mask; refresh it even
        # when the local grid itself did not change.
        if layer == "global" and self.visible and self.latest.get("local") is not None:
            self.signature["local"] = None
            self.publish_layer("local")

    def publish_layer(self, layer: str) -> None:
        msg = self.latest.get(layer)
        if msg is None or msg.info.width == 0 or msg.info.height == 0:
            return
        signature = self._local_signature(msg) if layer == "local" else grid_signature(msg)
        if signature == self.signature[layer]:
            return  # marker transient-local vẫn hiển thị; không dựng lại
        _topic, _out, alpha, z = LAYERS[layer]
        started = time.perf_counter()
        if layer == "local":
            if self.local_mode == "full":
                crop = local_view_crop(msg, self.local_view_m)
                marker = mesh_marker(msg, f"{layer}_costmap", alpha, z, cell_m=0.0, crop=crop, palette="sas")
            else:
                marker = new_obstacles_marker(
                    msg, self.latest.get("global"),
                    self.map_from(msg.header.frame_id or "odom"),
                    self.local_view_m, z, halo_m=self.inflation_m,
                )
            markers = [delete_all_marker(), window_marker(msg, self.local_view_m), marker]
        elif self.global_style == "texture":
            # ADR-026: texture mịn kiểu ảnh mẫu (tường mảnh, cyan, dải tím mép mềm); chỉ dựng lại khi costmap đổi.
            marker = texture_marker(msg, self.inscribed_m, self.inflation_m)
            markers = [delete_all_marker(), marker]
        else:
            # Global: giữ độ phân giải gốc của map (vd. 0.0125 m) ⇒ tường mảnh như map; chỉ dựng lại khi đổi.
            marker = mesh_marker(msg, f"{layer}_costmap", alpha, z, cell_m=0.0, palette="sas")
            markers = [delete_all_marker(), marker]
        self.pubs[layer].publish(MarkerArray(markers=markers))
        self.signature[layer] = signature
        self.get_logger().debug(
            f"{layer}: {len(marker.points) // 6} hình chữ nhật, {1000 * (time.perf_counter() - started):.0f} ms")

    def on_obstacles_3d(self, msg: OccupancyGrid) -> None:
        self.obst3d_latest = msg
        self.flush_obstacles_3d()

    def flush_obstacles_3d(self) -> None:
        """Dựng lại tối đa 1 lần / 2 s (octomap phát liên tục khi SLAM) và chỉ khi dữ liệu đổi."""
        msg = self.obst3d_latest
        if msg is None or time.monotonic() - self.obst3d_last_build < 2.0:
            return
        signature = grid_signature(msg)
        if signature == self.obst3d_signature:
            return
        marker = obstacles_3d_marker(msg)
        self.obst3d_pub.publish(MarkerArray(markers=[delete_all_marker()] + ([marker] if marker else [])))
        self.obst3d_signature = signature
        self.obst3d_last_build = time.monotonic()

    def on_map(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg
        self.flush_map()

    def flush_map(self) -> None:
        msg = self.latest_map
        if self.mode != "mesh" or msg is None or msg.info.width == 0 or msg.info.height == 0:
            return
        if time.monotonic() - self.map_last_build < 2.0:
            return
        signature = grid_signature(msg)
        if signature == self.map_signature:
            return
        self.map_pub.publish(MarkerArray(markers=[delete_all_marker(), map_mesh_marker(msg)]))
        self.map_signature = signature
        self.map_last_build = time.monotonic()

    def map_from(self, frame: str):
        """(tx, ty, yaw) của frame → map theo TF mới nhất; None nếu chưa có (AMCL chưa định vị)."""
        if frame == "map":
            return (0.0, 0.0, 0.0)
        try:
            t = self.tf_buffer.lookup_transform("map", frame, Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        return (float(t.translation.x), float(t.translation.y), yaw)

    def clear_layer(self, layer: str) -> None:
        self.pubs[layer].publish(MarkerArray(markers=[delete_all_marker()]))
        self.signature[layer] = None
        if layer == "global" and self.global_3d_signature is not None:
            self.global_3d_pub.publish(MarkerArray(markers=[delete_all_marker()]))
            self.global_3d_signature = None

    def on_visibility(self, msg: String) -> None:
        self.visible = msg.data.strip().lower().startswith("show")
        now = time.monotonic()
        fresh = [layer for layer in LAYERS
                 if now - self.received.get(layer, 0.0) < STALE_AFTER_S]
        if self.visible and not fresh and not self._visibility_warned:
            self._visibility_warned = True
            self.get_logger().warning(
                "Đã yêu cầu hiện costmap nhưng chưa có /global_costmap/costmap "
                "hoặc /local_costmap/costmap mới; kiểm tra lifecycle Nav2 "
                "(controller_server/planner_server active) — chưa thể vẽ lớp costmap."
            )
        if not self.visible:
            self._visibility_warned = False
        for layer in LAYERS:
            if layer == "global" and self.mode != "mesh":
                self.clear_layer(layer)
                continue
            if self.visible and now - self.received.get(layer, 0.0) < STALE_AFTER_S:
                self.signature[layer] = None
                self.publish_layer(layer)
            else:
                self.clear_layer(layer)

    def publish_global_3d(self) -> None:
        """Bản lưới tam giác của global costmap cho cửa sổ 3D — chỉ khi có subscriber và dữ liệu đổi."""
        msg = self.latest.get("global")
        if not self.visible or msg is None or self.global_3d_pub.get_subscription_count() == 0:
            return
        signature = grid_signature(msg)
        if signature == self.global_3d_signature:
            return
        marker = mesh_marker(msg, "global_costmap", 1.0, LAYERS["global"][3], cell_m=0.0, palette="sas")
        self.global_3d_pub.publish(MarkerArray(markers=[delete_all_marker(), marker]))
        self.global_3d_signature = signature

    def expire_stale(self) -> None:
        """Nav2 tắt / costmap im quá 2.5 s ⇒ xoá lớp để không đè lên map SLAM sau đó.

        The local new-obstacle layer must expire in both ``mesh`` and ``grid``
        modes; on GPU the global layer is still drawn by the Map display, but a
        stale local accent would otherwise remain on screen forever.
        """
        if self.mode == "mesh":
            self.publish_global_3d()
        now = time.monotonic()
        self._clear_stale_paths(now)
        for layer in LAYERS:
            if layer == "global" and self.mode != "mesh":
                continue
            if self.signature[layer] is not None and now - self.received.get(layer, 0.0) >= STALE_AFTER_S:
                self.clear_layer(layer)
                self.latest.pop(layer, None)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CostmapVisualizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
