import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    robot_config = os.path.join(share, "config", "robot.yaml")
    encoder_calibration = os.path.join(share, "config", "encoder_calibration.yaml")
    ekf_config = os.path.join(share, "config", "ekf.yaml")

    return LaunchDescription([
        # Keep the DDS participants usable across tunnel flaps. tun0 is deleted
        # and recreated by the tunnel service; a long-running participant can
        # stay bound to the old interface and never see the Pi again. The
        # watchdog restarts ONLY imu_filter when its local /imu/data output is
        # still silent after a real outage; RViz/EKF are never killed (doing
        # that made the 2D window close and reopen on every tunnel hiccup).
        Node(
            package="mecanum_robot",
            executable="tunnel_watchdog",
            name="tunnel_watchdog",
            respawn=True,
            respawn_delay=2.0,
            output="screen",
        ),
        # Existing laptop controller keeps hardware I/O, motion planning,
        # obstacle avoidance, joint states, and encoder-derived raw twist.
        Node(
            package="mecanum_robot",
            executable="controller",
            name="robot_controller",
            parameters=[robot_config, encoder_calibration],
            respawn=True,
            # 3 s so the old process is fully reaped before the replacement
            # starts; the controller refuses to run while a stale peer exists.
            respawn_delay=3.0,
            # Keep uncaught Python tracebacks in the per-process ROS log as
            # well as the app.py terminal. `screen` alone made exit code 1
            # visible without preserving the exception that caused it.
            output="both",
        ),
        # The ICM-20948 is on the Pi while Madgwick/EKF run on the laptop.
        # Normalize a copy of each sample to the laptop clock before filtering
        # so Pi/laptop wall-clock skew cannot make EKF TF wait on future data.
        # Keep the Pi-origin /imu/data_raw topic untouched for diagnostics.
        Node(
            package="mecanum_robot",
            executable="imu_timestamp_sync",
            name="imu_timestamp_sync",
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
        Node(
            package="imu_filter_madgwick",
            executable="imu_filter_madgwick_node",
            name="imu_filter_madgwick",
            parameters=[{
                "use_mag": False,
                "publish_tf": False,
                "world_frame": "enu",
                "remove_gravity_vector": False,
                # 6-DOF yaw has no magnetic heading reference; use a
                # conservative attitude covariance before differential fusion.
                "orientation_stddev": 0.15,
            }],
            remappings=[
                ("imu/data_raw", "/imu/data_raw_local"),
                ("imu/data", "/imu/data"),
            ],
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[ekf_config],
            # Preserve /odom for existing dashboard, SLAM and RViz consumers.
            remappings=[("odometry/filtered", "/odom")],
            respawn=True,
            respawn_delay=1.0,
            output="screen",
        ),
    ])
