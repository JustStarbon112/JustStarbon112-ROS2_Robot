"""SLAM Toolbox only (no RViz).

Started/stopped by the dashboard when switching between building a map and
localising on a saved one. RViz windows are owned by the main bringup so this
launch can be restarted without spawning duplicate viewers.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    return LaunchDescription([
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[os.path.join(share, "config", "slam_toolbox.yaml")],
            output="screen",
        ),
    ])
