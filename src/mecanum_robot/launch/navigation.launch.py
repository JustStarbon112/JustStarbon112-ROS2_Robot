"""Nav2 navigation stack (planner, controller, behaviours, BT navigator).

Requires a localisation source (AMCL or SLAM) already publishing map -> odom.
The controller server publishes cmd_vel_nav, the velocity smoother emits
/cmd_vel, Collision Monitor filters it into /cmd_vel_safe, and
robot_controller accepts only the filtered command in NAV mode. Teleop uses
/cmd_vel_teleop and is accepted only in MANUAL mode.
"""

import os
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    nav2_share = get_package_share_directory("nav2_bringup")

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(share, "config", "nav2_params.yaml"),
        description="Nav2 parameter file shared by AMCL and the navigation stack",
    )
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")

    def include_navigation(context):
        # Resolve package-relative BT trees at launch time and inject them into
        # the selected params file. This keeps the package relocatable and
        # makes the configured smoother part of both actual Nav2 goal flows.
        params_file = Path(LaunchConfiguration("params_file").perform(context)).resolve()
        params = yaml.safe_load(params_file.read_text(encoding="utf-8")) or {}
        bt_params = params.setdefault("bt_navigator", {}).setdefault("ros__parameters", {})
        robot_config = yaml.safe_load(
            (Path(share) / "config" / "robot.yaml").read_text(encoding="utf-8")
        ) or {}
        recovery = robot_config.get("mecanum_recovery", {})
        replacements = {
            "__RECOVERY_RETRIES__": str(max(1, min(4, int(recovery.get("recovery_retries", 3))))),
            "__BACKUP_DISTANCE__": f"{max(0.05, min(0.30, float(recovery.get('backup_distance', 0.20)))):.3f}",
            "__BACKUP_SPEED__": f"{max(0.02, min(0.10, float(recovery.get('backup_speed', 0.08)))):.3f}",
            "__SPIN_DISTANCE__": f"{max(0.35, min(1.57, float(recovery.get('spin_distance', 0.78)))):.3f}",
            "__WAIT_DURATION__": f"{max(0.5, min(3.0, float(recovery.get('wait_duration', 1.5)))):.2f}",
        }
        tree_paths = {}
        for config_name in ("mecanum_navigate_to_pose.xml", "mecanum_navigate_through_poses.xml"):
            source_tree = Path(share) / "behavior_trees" / config_name
            xml = source_tree.read_text(encoding="utf-8")
            for placeholder, value in replacements.items():
                xml = xml.replace(placeholder, value)
            handle = tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", prefix="mecanum_bt_", suffix=".xml", delete=False
            )
            with handle:
                handle.write(xml)
            tree_paths[config_name] = handle.name
        bt_params["default_nav_to_pose_bt_xml"] = tree_paths["mecanum_navigate_to_pose.xml"]
        bt_params["default_nav_through_poses_bt_xml"] = tree_paths[
            "mecanum_navigate_through_poses.xml"
        ]
        handle = tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", prefix="mecanum_nav2_", suffix=".yaml", delete=False
        )
        with handle:
            yaml.safe_dump(params, handle, sort_keys=False, allow_unicode=True)
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, "launch", "navigation_launch.py")
            ),
            launch_arguments={
                "params_file": handle.name,
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "autostart": "true",
            }.items(),
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[
                os.path.join(share, "config", "collision_monitor_params.yaml"),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="collision_monitor_lifecycle_manager",
            output="screen",
            parameters=[
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
                {"autostart": True},
                {"node_names": ["collision_monitor"]},
            ],
        )]

    return LaunchDescription([
        params_arg,
        use_sim_time_arg,
        OpaqueFunction(function=include_navigation),
    ])
