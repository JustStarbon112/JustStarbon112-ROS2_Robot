import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    # Prefer the config directory that run_gateway.sh mounts at /robot_config.
    # The image also carries a baked copy under share/, but the mount is what
    # the operator edits after `deploy_to_pi.sh`, so it has to win - otherwise
    # a changed robot.yaml on the Pi is silently ignored until the image is
    # rebuilt.
    mounted_config = "/robot_config/robot.yaml"
    config = mounted_config if os.path.isfile(mounted_config) else os.path.join(
        share, "config", "robot.yaml"
    )
    use_camera = LaunchConfiguration("camera")
    use_lidar = LaunchConfiguration("lidar")
    use_joy = LaunchConfiguration("joy")
    lidar_port = LaunchConfiguration("lidar_port")
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="false",
                              description="Enable USB camera only when explicitly requested"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("joy", default_value="true",
                              description="Run joy_node for a gamepad paired to the Pi"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/robot_lidar"),
        # Raspberry Pi: device transport only. No control/odometry/SLAM here.
        # Docker only restarts the container if its main process exits.  A
        # failure in this child node would otherwise leave the container and
        # LiDAR/IMU alive while both MCU telemetry topics silently disappear.
        Node(
            package="mecanum_robot", executable="hardware_bridge",
            name="hardware_bridge", parameters=[config], output="screen",
            respawn=True, respawn_delay=2.0,
        ),
        # MIT App Inventor HTTP input is translated to a dedicated ROS topic.
        # The laptop controller remains the only motor-command arbiter and
        # accepts that topic only while dashboard mode MIT is selected.
        Node(
            package="mecanum_robot", executable="mit_control_server",
            name="mit_control_server", output="screen",
            respawn=True, respawn_delay=2.0,
        ),
        Node(
            package="mecanum_robot", executable="icm20948", name="icm20948",
            parameters=[config], output="screen",
            # Recover only the I2C IMU node if sensor reads stall.
            respawn=True, respawn_delay=2.0,
        ),
        Node(package="mecanum_robot", executable="camera", name="usb_camera", parameters=[config], condition=IfCondition(use_camera), output="screen"),
        # DualShock 4 paired to the Pi via Bluetooth. /joy is relayed over the
        # ROS network to the laptop, where gamepad_driver turns it into
        # /cmd_vel_teleop (kept separate from Nav2's /cmd_vel).
        Node(
            package="joy", executable="joy_node", name="joy_node",
            parameters=[{
                "device_name": "Wireless Controller",
                "deadzone": 0.08,
                "autorepeat_rate": 20.0,
                "coalesce_interval_ms": 1,
            }],
            condition=IfCondition(use_joy), output="screen",
            # Retry until the controller is paired (js device appears).
            respawn=True, respawn_delay=2.0,
        ),
        # Run the C1 node directly so both relative `scan` and absolute `/scan`
        # publisher names are explicitly routed to the Pi-local throttle.
        # The upstream include only remapped the relative name; a driver build
        # publishing `/scan` bypassed it, leaving /scan_full and the laptop's
        # /scan/local empty while the LiDAR process looked healthy.
        Node(
            package="sllidar_ros2",
            executable="sllidar_node",
            name="sllidar_node",
            parameters=[{
                "channel_type": "serial",
                "serial_port": ParameterValue(lidar_port, value_type=str),
                "serial_baudrate": 460800,
                "frame_id": "laser",
                "inverted": False,
                "angle_compensate": True,
                "scan_mode": "Standard",
            }],
            remappings=[("scan", "/scan_full"), ("/scan", "/scan_full")],
            condition=IfCondition(use_lidar),
            respawn=True,
            respawn_delay=2.0,
            output="screen",
        ),
        Node(
            package="mecanum_robot", executable="scan_throttle", name="scan_throttle",
            parameters=[config], condition=IfCondition(use_lidar), output="screen",
        ),
    ])
