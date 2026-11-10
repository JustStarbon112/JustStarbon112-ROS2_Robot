"""AMCL localisation on a saved map (map_server + amcl + lifecycle manager).

This never runs together with SLAM Toolbox: both publish the map -> odom
transform. The dashboard stops SLAM before starting this launch.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    nav2_share = get_package_share_directory("nav2_bringup")
    saved_maps = list((Path.home() / "maps").glob("*.yaml"))
    default_map = str(max(saved_maps, key=lambda path: path.stat().st_mtime)) if saved_maps else str(
        Path.home() / "maps" / "mecanum_map.yaml"
    )

    map_arg = DeclareLaunchArgument(
        "map", default_value=default_map,
        description="Full path to the saved map .yaml file to localise against",
    )
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(share, "config", "nav2_params.yaml"),
        description="Nav2 parameter file shared by AMCL and the navigation stack",
    )
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "localization_launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": "true",
        }.items(),
    )

    return LaunchDescription([map_arg, params_arg, use_sim_time_arg, localization])
