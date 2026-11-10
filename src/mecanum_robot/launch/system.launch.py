import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "robot.launch.py"))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "desktop.launch.py"))),
    ])
