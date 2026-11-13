"""core.launch.py — "não" robot KHÔNG kèm giao diện.

Gồm đúng những node cần để ``/cmd_vel`` trở thành lệnh serial xuống ESP32/STM32
và để ``/odom`` + TF được phát ra:

    * robot_controller        (điều khiển, odometry, joint_states, gateway)
    * imu_filter_madgwick     (hướng IMU)
    * ekf_filter_node         (/odom)
    * robot_state_publisher   (TF)

KHÔNG mở RViz, KHÔNG mở dashboard, KHÔNG chạy gamepad. Dùng cho máy 2 khi chạy
``app3.py --core``: máy 2 trở thành não robot, nói chuyện thẳng với Pi gateway
(qua ``/robot/bridge/*/tx`` + ``/robot/bridge/*/rx``) mà không cần máy 1.

CẢNH BÁO: chỉ chạy MỘT nơi giữ não (máy 1 app2.py HOẶC máy 2 app3.py --core).
Hai nơi cùng chạy sẽ cùng ghi lệnh xuống một ESP32/STM32.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    xacro_path = os.path.join(share, "urdf", "mecanum_robot.urdf.xacro")
    robot_description = xacro.process_file(xacro_path).toxml()
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "state_estimation.launch.py")
            )
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
            output="screen",
        ),
    ])
