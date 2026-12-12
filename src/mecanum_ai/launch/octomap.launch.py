"""Bản đồ 3D OctoMap từ /camera/points_3d (ADR-017) — chỉ có nghĩa khi đang SLAM (cần frame `map`).

Dashboard tự chạy launch này cùng SLAM khi `MECANUM_CAMERA_3D=1`. Xuất `/octomap_binary`, `/octomap_full` và
`/map_3d_obstacles` (chiếu 2D các voxel 0.03–0.60 m). Lưu: `scripts/save_map_3d.sh <đường_dẫn_map>`.

``map_file:=<map>_3d.bt`` (ADR-029): chế độ XEM khi AMCL + Nav2 — nạp bản đồ 3D đã lưu, phát voxel
`/octomap_point_cloud_centers` cho RViz 3D (latch), KHÔNG nghe camera (không sửa map đã lưu) và KHÔNG phát `/map_3d_obstacles`
(Nav2 đã có map_server nạp `<map>_3d.yaml`).
"""
import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OCTOMAP_PARAMS = {
    "frame_id": "map", "base_frame_id": "base_footprint", "resolution": 0.05,
    "sensor_model.max_range": 3.0, "sensor_model.hit": 0.7, "sensor_model.miss": 0.4,
    "occupancy_min_z": 0.03, "occupancy_max_z": 0.60,
    "point_cloud_min_z": 0.03, "point_cloud_max_z": 0.70,
    "filter_ground_plane": False, "latch": False,
}


def view_params(map_file: str) -> dict:
    """Tham số chế độ xem: nạp file, latch để RViz mở sau vẫn nhận voxel."""
    return {**OCTOMAP_PARAMS, "octomap_path": map_file, "latch": True}


def _setup(context):
    try:
        get_package_share_directory("octomap_server")
    except PackageNotFoundError:
        return [LogInfo(msg="[octomap] chưa cài ros-humble-octomap-server — bỏ qua bản đồ 3D.")]
    cpus = LaunchConfiguration("cpu_set").perform(context).strip()
    prefix = "nice -n 10" + (f" taskset -c {cpus}" if cpus else "")
    map_file = os.path.expanduser(LaunchConfiguration("map_file").perform(context).strip())
    if map_file:
        if not os.path.isfile(map_file):
            return [LogInfo(msg=f"[octomap] không thấy {map_file} — bỏ qua hiển thị bản đồ 3D.")]
        return [Node(
            package="octomap_server", executable="octomap_server_node", name="octomap_view",
            output="screen", prefix=prefix, parameters=[view_params(map_file)],
            remappings=[("cloud_in", "/octomap_view/cloud_unused"),
                        ("projected_map", "/octomap_view/projected_unused")]),
            # octomap_server chỉ phát sau khi chèn cloud ⇒ kích một lần bằng điểm ngoài dải z (bản đồ không đổi).
            ExecuteProcess(cmd=["python3", "-m", "mecanum_ai.octomap_kick"], name="octomap_view_kick", output="screen")]
    return [Node(
        package="octomap_server", executable="octomap_server_node", name="octomap_server",
        output="screen", prefix=prefix, parameters=[OCTOMAP_PARAMS],
        remappings=[("cloud_in", LaunchConfiguration("cloud_topic").perform(context)),
                    ("projected_map", "/map_3d_obstacles")])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cloud_topic", default_value="/camera/points_3d"),
        DeclareLaunchArgument("cpu_set", default_value="12-19"),
        DeclareLaunchArgument("map_file", default_value="",
                              description="<map>_3d.bt: chỉ hiển thị bản đồ 3D đã lưu (AMCL + Nav2), không cập nhật"),
        OpaqueFunction(function=_setup),
    ])
