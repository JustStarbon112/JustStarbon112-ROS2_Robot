"""Chèn lớp 3D từ camera (ADR-017/079/080) vào params Nav2 — opt-in theo launch arg.

Không sửa ``config/nav2_params.yaml`` trên đĩa: hàm nhận dict params đã đọc, trả bản sao có thêm
- local costmap (ADR-048): ``voxel_layer`` (nav2_costmap_2d::VoxelLayer) đọc ``/camera/points_3d``, đặt TRƯỚC
  inflation; ``obstacle_layer`` của LiDAR giữ nguyên.
- global costmap (ADR-080, riêng ``voxel_global:=true``): ``voxel_layer`` đọc
  ``/slam/voxel_projected_cloud`` (cloud đã xác nhận camera+LiDAR của ADR-079), chèn sau static,
  trước inflation. Không dùng raw ``/camera/points_3d`` ở global (ADR-048).
- global costmap (tuỳ chọn, khi có map 3D đã lưu): static layer thứ hai đọc ``/map_3d_obstacles``.
Tắt mọi flag ⇒ params y hệt hiện trạng (luật 4).
"""
from __future__ import annotations

import copy

VOXEL_LAYER = {
    "plugin": "nav2_costmap_2d::VoxelLayer",
    "enabled": True,
    "publish_voxel_map": False,      # không publish lưới voxel (tiết kiệm CPU/RViz)
    "origin_z": 0.0,
    "z_resolution": 0.05,
    "z_voxels": 12,                  # 0–0.60 m
    "max_obstacle_height": 0.60,
    "mark_threshold": 1,             # ADR-025: ≥ 2 voxel/cột (vật cao ≥ 10 cm) — 1 điểm depth nhiễu không bịt khe
    "unknown_threshold": 15,
    "combination_method": 1,         # max với các lớp trước
    "observation_sources": "camera yolo",
    "camera": {
        "topic": "/camera/points_3d",
        "data_type": "PointCloud2",
        "marking": True,
        "clearing": True,
        "min_obstacle_height": 0.08,  # ADR-025: trên sai số sàn của depth 3D (0.03 đánh dấu nhiễu sàn)
        "max_obstacle_height": 0.60,
        "obstacle_max_range": 2.0,    # ADR-025: depth xa > 2 m sai số lớn
        "obstacle_min_range": 0.0,
        "raytrace_max_range": 3.0,
        "raytrace_min_range": 0.0,
        "expected_update_rate": 0.0,  # camera 0.5–3 Hz thích ứng: không coi chậm là lỗi
        "observation_persistence": 0.0,
        "inf_is_valid": False,
    },
    # ADR-041: vật YOLO nhận ra (vị trí 3D từ LiDAR/depth) — chỉ ĐÁNH DẤU; tia depth của nguồn "camera" xoá khi vật đi khỏi.
    "yolo": {
        "topic": "/scene/obstacles",
        "data_type": "PointCloud2",
        "marking": True,
        "clearing": False,
        "min_obstacle_height": 0.08,
        "max_obstacle_height": 0.60,
        "obstacle_max_range": 2.5,
        "obstacle_min_range": 0.0,
        "raytrace_max_range": 3.0,
        "raytrace_min_range": 0.0,
        "expected_update_rate": 0.0,
        "observation_persistence": 0.0,
        "inf_is_valid": False,
    },
}

# ADR-080: global VoxelLayer chỉ đọc cloud đã xác nhận của ADR-079 (không phải depth raw).
# Binning phải khớp SlamVoxelParams: origin_z=0, z_resolution=0.05, z_voxels=12.
GLOBAL_VOXEL_LAYER = {
    "plugin": "nav2_costmap_2d::VoxelLayer",
    "enabled": True,
    "publish_voxel_map": False,
    "origin_z": 0.0,
    "z_resolution": 0.05,
    "z_voxels": 12,
    "max_obstacle_height": 0.60,
    "mark_threshold": 2,             # ≥ 2 voxel/cột (~10 cm) để chặn nhiễu 1 điểm
    "unknown_threshold": 15,
    "combination_method": 1,         # max: chỉ THÊM cost, không xoá tường static
    "observation_sources": "slam_voxel",
    "slam_voxel": {
        "topic": "/slam/voxel_projected_cloud",
        "data_type": "PointCloud2",
        "marking": True,
        "clearing": True,            # cloud cập nhật ⇒ vật đi thì clear theo tia
        "min_obstacle_height": 0.08,
        "max_obstacle_height": 0.60,
        "obstacle_max_range": 2.0,
        "obstacle_min_range": 0.0,
        "raytrace_max_range": 2.5,
        "raytrace_min_range": 0.0,
        "expected_update_rate": 0.0,
        "observation_persistence": 0.0,
        "inf_is_valid": False,
    },
}


def add_global_voxel_layer(params: dict, topic: str = "/slam/voxel_projected_cloud") -> dict:
    """ADR-080: chèn global ``voxel_layer`` giữa ``static_layer`` và ``inflation_layer``."""
    out = copy.deepcopy(params)
    glob = out["global_costmap"]["global_costmap"]["ros__parameters"]
    plugins = list(glob.get("plugins", []))
    if "voxel_layer" not in plugins:
        idx = plugins.index("static_layer") + 1 if "static_layer" in plugins else 0
        if "inflation_layer" in plugins:
            idx = min(idx, plugins.index("inflation_layer"))
        plugins.insert(idx, "voxel_layer")
    glob["plugins"] = plugins
    layer = copy.deepcopy(GLOBAL_VOXEL_LAYER)
    layer["slam_voxel"]["topic"] = topic
    glob["voxel_layer"] = layer
    return out


def add_camera_3d_layers(params: dict, cloud_topic: str = "/camera/points_3d",
                         obstacles_map_topic: str | None = None) -> dict:
    out = copy.deepcopy(params)
    local = out["local_costmap"]["local_costmap"]["ros__parameters"]
    plugins = list(local.get("plugins", []))
    if "voxel_layer" not in plugins:
        idx = plugins.index("inflation_layer") if "inflation_layer" in plugins else len(plugins)
        plugins.insert(idx, "voxel_layer")
    local["plugins"] = plugins
    layer = copy.deepcopy(VOXEL_LAYER)
    layer["camera"]["topic"] = cloud_topic
    local["voxel_layer"] = layer
    glob = out["global_costmap"]["global_costmap"]["ros__parameters"]
    # ADR-048 (thay phần global của ADR-041): voxel camera/YOLO CHỈ ở LOCAL costmap (cuộn 6 m, xoá liên tục). Trong global (không cuộn) nhiễu
    # depth tích luỹ khắp map và chỉ xoá được trong tầm nhìn camera ⇒ inflation phủ map, planner hết đường. Global: map tĩnh + LiDAR (ADR-041).
    if obstacles_map_topic:
        gplugins = list(glob.get("plugins", []))
        if "static_layer_3d" not in gplugins:     # map 3D đã lưu ngay sau map tĩnh, trước các lớp vật cản sống
            idx = gplugins.index("static_layer") + 1 if "static_layer" in gplugins else 0
            gplugins.insert(idx, "static_layer_3d")
        glob["plugins"] = gplugins
        glob["static_layer_3d"] = {
            "plugin": "nav2_costmap_2d::StaticLayer",
            "map_topic": obstacles_map_topic,
            "map_subscribe_transient_local": True,
            "use_maximum": True,      # chỉ THÊM vật cản, không xoá vật cản của map LiDAR
            "trinary_costmap": True,
        }
    return out


def find_map_3d_bt(localization_map: str | None) -> str | None:
    """``<map>_3d.bt`` (OctoMap đã lưu) cạnh map AMCL — cùng quy tắc tên với ``find_map_3d`` (ADR-029)."""
    return find_map_3d(localization_map, suffix="_3d.bt")


def find_map_3d(localization_map: str | None, suffix: str = "_3d.yaml") -> str | None:
    """Tìm ``<map>_3d.yaml`` cạnh map AMCL đang dùng.

    Lưu map tạo ``<tên>_3d.yaml`` nhưng AMCL thường nạp bản chuẩn hoá ``<tên>_normalized.yaml``
    ⇒ thử ``<tên>_normalized_3d.yaml`` rồi tới ``<tên>_3d.yaml`` (map 3D có origin riêng trong YAML,
    map_server đặt đúng vị trí trong frame ``map``).
    """
    from pathlib import Path

    if not localization_map:
        return None
    stem_path = Path(str(localization_map)).with_suffix("")
    names = [stem_path.name]
    if stem_path.name.endswith("_normalized"):
        names.append(stem_path.name[: -len("_normalized")])
    for name in names:
        candidate = stem_path.with_name(name + suffix)
        if candidate.is_file():
            return str(candidate)
    return None


def add_new_obstacle_layer(params: dict, topic: str = "/perception/new_obstacles_map") -> dict:
    """ADR-048: vật cản MỚI đã xác nhận (LiDAR + camera đối chiếu map, node ``map_change``) ⇒ global costmap.

    StaticLayer thứ hai ngay sau map tĩnh: ``use_maximum`` (chỉ THÊM, không xoá tường map), ``subscribe_to_updates`` (vật đi ⇒ node gửi lưới mới ⇒ tự
    xoá). Planner đổi đường quanh vật mới; nhiễu 1 khung camera không vào được (node chỉ phát ô đã đủ chứng cứ).
    """
    out = copy.deepcopy(params)
    glob = out["global_costmap"]["global_costmap"]["ros__parameters"]
    plugins = list(glob.get("plugins", []))
    if "new_obstacles_layer" not in plugins:
        idx = plugins.index("static_layer") + 1 if "static_layer" in plugins else 0
        plugins.insert(idx, "new_obstacles_layer")
    glob["plugins"] = plugins
    glob["new_obstacles_layer"] = {
        "plugin": "nav2_costmap_2d::StaticLayer",
        "map_topic": topic,
        "map_subscribe_transient_local": True,
        "subscribe_to_updates": True,
        "use_maximum": True,
        "trinary_costmap": True,
    }
    return out
