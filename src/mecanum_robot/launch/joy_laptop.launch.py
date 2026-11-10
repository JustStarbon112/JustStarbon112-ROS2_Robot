"""Launch joy_node on the laptop.

Used by the dashboard to read a USB / usbipd-passthrough controller from
device_id 0 (js0). To select a named Bluetooth controller manually, pass a
non-empty device_name launch argument.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device_name = LaunchConfiguration("device_name")
    return LaunchDescription([
        DeclareLaunchArgument(
            "device_name",
            default_value="",
            description="SDL joystick name; empty selects device_id (js0).",
        ),
        Node(
            package="joy",
            executable="joy_node",
            name="joy_node",
            parameters=[{
                "device_name": device_name,
                "device_id": 0,
                "deadzone": 0.08,
                "autorepeat_rate": 20.0,
                "coalesce_interval_ms": 1,
            }],
            output="screen",
            # Retry until the controller is paired/attached (js device appears).
            respawn=True, respawn_delay=2.0,
        ),
    ])
