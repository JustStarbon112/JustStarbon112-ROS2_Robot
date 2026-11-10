"""Launch the WSL2 UDP gamepad bridge (Windows controller -> /joy).

WSL2 cannot see the Windows Bluetooth stack.  ``tools/windows/joy_win_sender.py``
runs on Windows, reads the pad and streams it over UDP; this launch starts the
``joy_udp_bridge`` node that turns that stream back into ``sensor_msgs/Joy`` on
``/joy`` for ``gamepad_driver``.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "port", default_value="9978",
            description="UDP port the Windows sender targets.",
        ),
        DeclareLaunchArgument(
            "bind_host", default_value="0.0.0.0",
            description="Local address to bind (0.0.0.0 accepts localhost and LAN).",
        ),
        DeclareLaunchArgument(
            "windows_l1_bit", default_value="4",
            description="WinMM button bit that represents the physical L1 deadman.",
        ),
        Node(
            package="mecanum_robot",
            executable="joy_bridge",
            name="joy_udp_bridge",
            parameters=[{
                "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                "bind_host": LaunchConfiguration("bind_host"),
                "windows_l1_bit": ParameterValue(
                    LaunchConfiguration("windows_l1_bit"), value_type=int
                ),
            }],
            output="screen",
        ),
    ])
