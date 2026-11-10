"""Launch only the 3D robot window (RViz).

The 2D map window and the 3D robot window are split so the operator can
open and close the 3D view from the dashboard without touching the rest of
the stack (controller, EKF, robot_state_publisher, ...).
"""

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
            package="rviz2",
            executable="rviz2",
            name="rviz_robot_3d",
            arguments=["-d", os.environ.get("MECANUM_RVIZ_3D_CONFIG", os.path.join(share, "rviz", "mecanum_robot_3d.rviz"))],
            # No respawn: this window is optional, so closing it has to stick.
            respawn=False,
            output="screen",
        ),
    ])
