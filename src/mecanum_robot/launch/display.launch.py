import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

from mecanum_robot.graphics import stable_graphics_actions


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    xacro_path = os.path.join(share, "urdf", "mecanum_robot.urdf.xacro")
    robot_description = xacro.process_file(xacro_path).toxml()
    return LaunchDescription([
        *stable_graphics_actions(),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
            output="screen",
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(share, "config", "mecanum.rviz")],
            output="screen",
        ),
    ])
