"""Camera + LiDAR 2D → 3D (ADR-017). Chỉ chạy trên laptop; Pi không đổi gì.

- camera_hub: 1 kết nối MJPEG tới Pi, phát lại ở 127.0.0.1:8090 (dashboard + depth node dùng chung).
- depth_3d:   Depth Anything V2-Small (GPU) + LiDAR → /camera/points_3d. Chạy bằng python của venv
              (onnxruntime-gpu), ưu tiên thấp (nice 10) và ghim vào nhóm lõi riêng để không tranh với Nav2.
- scene_perception (perception:=true, ADR-027): YOLO11n + điểm 3D → /scene, /scene/markers (chỉ quan sát).
- octomap: launch/octomap.launch.py (dashboard chạy cùng SLAM; mapping:=true để chạy kèm ở đây).
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _setup(context):
    share = get_package_share_directory("mecanum_ai")
    venv_python = os.path.expanduser(LaunchConfiguration("venv_python").perform(context))
    cpus = LaunchConfiguration("cpu_set").perform(context).strip()
    mapping = LaunchConfiguration("mapping").perform(context).lower() == "true"
    perception = LaunchConfiguration("perception").perform(context).lower() == "true"
    map_change = LaunchConfiguration("map_change").perform(context).lower() == "true"
    slam_voxel = LaunchConfiguration("slam_voxel").perform(context).lower() == "true"
    prefix = ["nice", "-n", "10"] + (["taskset", "-c", cpus] if cpus else [])
    actions = []
    if not Path(venv_python).is_file():
        return [LogInfo(msg=f"[camera_3d] KHÔNG tìm thấy {venv_python} — xem docs/PLAN_CAMERA_LIDAR_AI.md mục 3D; bỏ qua.")]
    actions.append(ExecuteProcess(
        cmd=prefix + ["python3", "-m", "mecanum_ai.camera_hub",
                      "--port", LaunchConfiguration("hub_port").perform(context)],
        name="camera_hub", output="screen"))
    actions.append(ExecuteProcess(
        cmd=prefix + [venv_python, "-m", "mecanum_ai.depth_3d_node", "--ros-args",
                      "-r", "__node:=depth_3d",
                      "-p", f"config_file:={os.path.join(share, 'config', 'depth_3d.yaml')}"],
        name="depth_3d", output="screen",
        additional_env={"MECANUM_CAMERA_3D_MAPPING": "1" if mapping else "0",
                        "MECANUM_CAMERA_HUB_SNAPSHOT":
                            f"http://127.0.0.1:{LaunchConfiguration('hub_port').perform(context)}/snapshot"}))
    if perception:
        actions.append(ExecuteProcess(
            cmd=prefix + [venv_python, "-m", "mecanum_ai.scene_perception_node", "--ros-args",
                          "-r", "__node:=scene_perception",
                          "-p", f"config_file:={os.path.join(share, 'config', 'scene_perception.yaml')}"],
            name="scene_perception", output="screen",
            additional_env={"MECANUM_CAMERA_HUB_SNAPSHOT":
                            f"http://127.0.0.1:{LaunchConfiguration('hub_port').perform(context)}/snapshot"}))
    if map_change:  # ADR-048: đối chiếu bản đồ ⇒ vật cản mới xác nhận cho Nav2 (python hệ thống — chỉ numpy/cv2)
        actions.append(ExecuteProcess(
            cmd=prefix + ["python3", "-m", "mecanum_ai.map_change_node", "--ros-args",
                          "-r", "__node:=map_change",
                          "--params-file", os.path.join(share, "config", "map_change.yaml")],
            name="map_change", output="screen"))
    if slam_voxel:  # ADR-079: gộp camera+LiDAR vào map SLAM khi lưu (mặc định tắt)
        actions.append(ExecuteProcess(
            cmd=prefix + ["python3", "-m", "mecanum_ai.slam_voxel_fusion_node", "--ros-args",
                          "-r", "__node:=slam_voxel",
                          "--params-file", os.path.join(share, "config", "slam_voxel.yaml")],
            name="slam_voxel_fusion", output="screen"))
    if mapping:  # tương thích cũ: mapping:=true ⇒ chạy luôn octomap (dashboard tự chạy cùng SLAM)
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "octomap.launch.py")), launch_arguments={"cpu_set": cpus}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mapping", default_value="false",
                              description="true: chạy octomap_server để tạo bản đồ 3D (khi đang SLAM)"),
        DeclareLaunchArgument("perception", default_value="false",
                              description="true: nhận diện vật thể YOLO11n → /scene (ADR-027)"),
        DeclareLaunchArgument("map_change", default_value="false",
                              description="true: đối chiếu LiDAR + camera với map ⇒ vật cản mới cho Nav2 (ADR-048)"),
        DeclareLaunchArgument("slam_voxel", default_value="false",
                              description="true: gộp vật cản 3D camera+LiDAR vào map SLAM khi lưu (ADR-079)"),
        DeclareLaunchArgument("venv_python", default_value="~/.venvs/mecanum_ai/bin/python"),
        DeclareLaunchArgument("cpu_set", default_value="12-19",
                              description="Lõi CPU cho các node 3D (rỗng = không ghim)"),
        DeclareLaunchArgument("hub_port", default_value="8090"),
        OpaqueFunction(function=_setup),
    ])
