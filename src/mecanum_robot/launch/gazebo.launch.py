import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    model_root = os.path.join(share, "gazebo", "models")
    world = os.path.join(share, "gazebo", "worlds", "mecanum_robot.world")
    existing_models = os.environ.get("GAZEBO_MODEL_PATH", "")
    model_path = model_root if not existing_models else model_root + os.pathsep + existing_models

    gazebo = ExecuteProcess(
        cmd=["/usr/bin/gazebo", "--verbose", world],
        output="screen",
        additional_env={
            "GAZEBO_MODEL_PATH": model_path,
            "GAZEBO_MODEL_DATABASE_URI": "",
            "LIBGL_ALWAYS_SOFTWARE": "1",
            "QT_X11_NO_MITSHM": "1",
        },
        on_exit=Shutdown(reason="Gazebo closed"),
    )
    return LaunchDescription([gazebo])
