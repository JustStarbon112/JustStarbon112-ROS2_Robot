"""AMCL localisation + Nav2 navigation + Nav2 RViz, on a saved map.

One-shot convenience launch for CLI use. The dashboard starts
``localization.launch.py`` and ``navigation.launch.py`` separately so it can
control the two stages independently.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mecanum_robot.graphics import stable_graphics_actions


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    saved_maps = list((Path.home() / "maps").glob("*.yaml"))
    default_map = str(max(saved_maps, key=lambda path: path.stat().st_mtime)) if saved_maps else str(
        Path.home() / "maps" / "mecanum_map.yaml"
    )

    map_arg = DeclareLaunchArgument("map", default_value=default_map)
    params_arg = DeclareLaunchArgument(
        "params_file", default_value=os.path.join(share, "config", "nav2_params.yaml")
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true")

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "localization.launch.py")),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "navigation.launch.py")),
        launch_arguments={"params_file": LaunchConfiguration("params_file")}.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz_nav2",
        arguments=[
            "-d",
            os.environ.get(
                "MECANUM_RVIZ_NAV2_CONFIG",
                os.path.join(share, "rviz", "mecanum_nav2.rviz"),
            ),
        ],
        respawn=True,
        respawn_delay=1.0,
        output="screen",
    )

    return LaunchDescription([*stable_graphics_actions(), map_arg, params_arg, rviz_arg, localization, navigation, rviz])
