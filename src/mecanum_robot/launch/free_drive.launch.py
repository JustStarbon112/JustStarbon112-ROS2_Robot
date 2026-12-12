"""Lightweight free-drive stack: no AMCL, Nav2, SLAM, RViz or costmap node.

Used by ``run_robot.sh --free``.  It keeps the robot controller, EKF/IMU,
robot_state_publisher and gamepad so the dashboard can drive the chassis in
MANUAL mode while camera/YOLO run separately via ``camera_3d.launch.py``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    xacro_path = os.path.join(share, "urdf", "mecanum_robot.urdf.xacro")
    robot_description = Command([
        FindExecutable(name="xacro"), " ", xacro_path,
        " camera_tf:=", LaunchConfiguration("camera_tf"),
        " camera_xyz:='", LaunchConfiguration("camera_xyz"), "'",
        " camera_rpy:='", LaunchConfiguration("camera_rpy"), "'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("camera_tf", default_value="true"),
        DeclareLaunchArgument("camera_xyz", default_value=""),
        DeclareLaunchArgument("camera_rpy", default_value=""),
        # controller + IMU/EKF + tunnel watchdog; costmap_visualizer is skipped.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "state_estimation.launch.py")
            ),
            launch_arguments={"visualizer": "false"}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
            respawn=True,
            respawn_delay=1.0,
            output="screen",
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
    ])
