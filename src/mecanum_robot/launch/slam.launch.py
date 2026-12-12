"""SLAM Toolbox only (no RViz).

Started/stopped by the dashboard when switching between building a map and
localising on a saved one. RViz windows are owned by the main bringup so this
launch can be restarted without spawning duplicate viewers.

ADR-048: ``map_file_name`` (pose graph đã lưu, không đuôi) + ``map_start_pose`` ("x,y,yaw" trên map đó) ⇒ TIẾP TỤC map cũ đúng chỗ
robot đang đứng. Trước đây hai tham số này không được khai báo ⇒ SLAM luôn dựng map mới chồng lệch lên map cũ.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def resume_parameters(map_file_name: str, map_start_pose: str) -> dict:
    """Tham số slam_toolbox để nạp pose graph cũ tại ``map_start_pose``; rỗng ⇒ map mới."""
    name = (map_file_name or "").strip()
    if not name:
        return {}
    try:
        x, y, yaw = (float(v) for v in str(map_start_pose).replace("[", "").replace("]", "").split(","))
    except ValueError as exc:
        raise ValueError("map_start_pose phải là 'x,y,yaw' khi tiếp tục map cũ") from exc
    return {"map_file_name": name, "map_start_pose": [x, y, yaw], "map_start_at_dock": False}


def _setup(context):
    share = get_package_share_directory("mecanum_robot")
    params = [os.path.join(share, "config", "slam_toolbox.yaml")]
    extra = resume_parameters(LaunchConfiguration("map_file_name").perform(context),
                              LaunchConfiguration("map_start_pose").perform(context))
    if extra:
        params.append(extra)
    return [Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                 parameters=params, output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_file_name", default_value="", description="pose graph đã lưu (không đuôi) để tiếp tục"),
        DeclareLaunchArgument("map_start_pose", default_value="", description="x,y,yaw của robot TRÊN map cũ"),
        OpaqueFunction(function=_setup),
    ])
