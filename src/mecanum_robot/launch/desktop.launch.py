import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

from mecanum_robot.graphics import stable_graphics_actions


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    xacro_path = os.path.join(share, "urdf", "mecanum_robot.urdf.xacro")
    robot_description = xacro.process_file(xacro_path).toxml()
    return LaunchDescription([
        *stable_graphics_actions(),
        # The 3D robot window is optional: app.py starts with the dashboard
        # and the 2D map window only, and the operator opens/closes the 3D
        # view from the dashboard.  app2.py asks for it explicitly.
        DeclareLaunchArgument("rviz_3d", default_value="false",
                              description="Start the 3D robot RViz window as well"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "state_estimation.launch.py")
            )
        ),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": robot_description}], respawn=True, respawn_delay=1.0, output="screen"),
        Node(
            package="mecanum_robot",
            executable="rviz_mode_manager",
            name="rviz_mode_manager",
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "rviz_3d.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("rviz_3d")),
        ),
        Node(
            package="mecanum_robot",
            executable="gamepad",
            name="gamepad_driver",
            parameters=[os.path.join(share, "config", "gamepad.yaml")],
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
        Node(
            package="mecanum_robot", executable="labview_tcp_sender",
            name="labview_tcp_sender", parameters=[{"host": "", "port": 5000}],
            respawn=True, respawn_delay=2.0, output="screen",
        ),
    ])
