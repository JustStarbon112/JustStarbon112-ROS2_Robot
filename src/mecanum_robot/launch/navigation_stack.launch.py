"""Nav2 stack dùng bởi dashboard.

Copy tối giản của ``nav2_bringup/navigation_launch.py`` (Humble) chỉ để đặt
``bond_timeout`` cho lifecycle manager. ADR-087: bản gốc hard-code-manager
không nhận params_file, còn Humble không khai báo ``service_timeout``; dashboard
tự fallback transition nếu autostart kẹt. ADR-088: manager bị trì hoãn 3 s
(``TimerAction``) để discovery ổn định; dashboard fallback dùng CLI ``--no-daemon``.
Không đổi node list hay remapping.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
        # ADR-128: collision_monitor used to have a separate lifecycle manager.
        # That manager plus the dashboard fallback raced change_state during
        # the same startup window.  Keep one owner and configure
        # collision_monitor after the local costmap/controller nodes.
        "collision_monitor",
    ]
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    parameters = [params_file, {"use_sim_time": use_sim_time}]

    def server(package, executable, name, extra_remaps=()):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=parameters,
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + list(extra_remaps),
        )

    load_nodes = [
        server("nav2_controller", "controller_server", "controller_server",
               [("cmd_vel", "cmd_vel_nav")]),
        server("nav2_smoother", "smoother_server", "smoother_server"),
        server("nav2_planner", "planner_server", "planner_server"),
        server("nav2_behaviors", "behavior_server", "behavior_server"),
        server("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        server("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),
        server("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother",
               [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")]),
        # ADR-088: trì hoãn manager 3 s để 7 server đã discovery ổn định trước
        # khi tạo service client/gọi change_state. Fallback dashboard vẫn bật.
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_navigation",
                    output="screen",
                    parameters=[
                        {"use_sim_time": use_sim_time},
                        {"autostart": autostart},
                        {"node_names": lifecycle_nodes},
                        # Chỉ bond_timeout có tác dụng trên Humble. ADR-088:
                        # dashboard fallback nếu change_state response trễ.
                        # ADR-151: 15 s aborted bringup when one bond heartbeat came late.
                        {"bond_timeout": 30.0},
                        {"bond_respawn_max_duration": 30.0},
                        {"attempt_respawn_reconnection": True},
                    ],
                )
            ],
        ),
    ]

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"))
    ld.add_action(DeclareLaunchArgument(
        "params_file",
        default_value="",
        description="Params Nav2 đã được dashboard merge (vehicle/profile/virtual)."))
    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="false"))
    ld.add_action(DeclareLaunchArgument("autostart", default_value="true"))
    ld.add_action(DeclareLaunchArgument("use_respawn", default_value="false"))
    ld.add_action(DeclareLaunchArgument("log_level", default_value="info"))
    for action in load_nodes:
        ld.add_action(action)
    return ld
