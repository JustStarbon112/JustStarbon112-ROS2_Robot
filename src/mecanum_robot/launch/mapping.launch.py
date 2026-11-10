import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mecanum_robot.graphics import stable_graphics_actions


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    return LaunchDescription([
        DeclareLaunchArgument(
            "map_file_name", default_value="",
            description="Serialized slam_toolbox pose graph basename for continued mapping",
        ),
        DeclareLaunchArgument(
            "map_start_at_dock", default_value="false",
            description="Resume the serialized graph near its first/dock node",
        ),
        *stable_graphics_actions(),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[
                os.path.join(share, "config", "slam_toolbox.yaml"),
                {
                    "map_file_name": LaunchConfiguration("map_file_name"),
                    "map_start_at_dock": ParameterValue(
                        LaunchConfiguration("map_start_at_dock"), value_type=bool
                    ),
                },
            ],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz_mapping",
            arguments=["-d", os.environ.get("MECANUM_RVIZ_MAPPING_CONFIG", os.path.join(share, "rviz", "mecanum_mapping.rviz"))],
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz_robot_3d",
            arguments=["-d", os.environ.get("MECANUM_RVIZ_3D_CONFIG", os.path.join(share, "rviz", "mecanum_robot_3d.rviz"))],
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
    ])
