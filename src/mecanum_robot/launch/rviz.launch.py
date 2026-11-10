import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

from mecanum_robot.graphics import stable_graphics_actions


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    return LaunchDescription([
        *stable_graphics_actions(),
        Node(
            package="rviz2", executable="rviz2",
            name="rviz_mapping",
            arguments=["-d", os.environ.get("MECANUM_RVIZ_MAPPING_CONFIG", os.path.join(share, "rviz", "mecanum_mapping.rviz"))],
            respawn=True, respawn_delay=1.0, output="screen",
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz_robot_3d",
            arguments=["-d", os.environ.get("MECANUM_RVIZ_3D_CONFIG", os.path.join(share, "rviz", "mecanum_robot_3d.rviz"))],
            respawn=True, respawn_delay=1.0, output="screen",
        ),
    ])
