"""AMCL localization stack dùng bởi dashboard.

Copy tối giản của ``nav2_bringup/localization_launch.py`` (Humble) chỉ để đặt
``bond_timeout`` cho lifecycle manager. ADR-087: Humble **không** khai báo
``service_timeout`` (truyền vào cũng bị bỏ qua và gây log "Failed to get
parameters"), nên dashboard tự khôi phục transition khi autostart kẹt.
ADR-088: manager bị trì hoãn 3 s (``TimerAction``) để discovery ổn định trước
khi gọi ``change_state``; dashboard fallback dùng CLI ``--no-daemon``.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    parameters = [params_file, {"use_sim_time": use_sim_time}]

    def node(package, executable, name, extra_parameters=()):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=parameters + list(extra_parameters),
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        )

    load_nodes = [
        node("nav2_map_server", "map_server", "map_server",
             [{"yaml_filename": map_yaml}]),
        node("nav2_amcl", "amcl", "amcl"),
        # ADR-088: trì hoãn manager 3 s để map_server/amcl đã discovery ổn định
        # trước khi manager tạo service client và gọi change_state. Dashboard
        # vẫn có fallback nếu response endpoint chưa khớp kịp.
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_localization",
                    output="screen",
                    parameters=[
                        {"use_sim_time": use_sim_time},
                        {"autostart": autostart},
                        {"node_names": ["map_server", "amcl"]},
                        # Chỉ bond_timeout có tác dụng trên Humble. ADR-088:
                        # dashboard fallback nếu change_state response trễ.
                        {"bond_timeout": 15.0},
                        {"bond_respawn_max_duration": 30.0},
                        {"attempt_respawn_reconnection": True},
                    ],
                )
            ],
        ),
    ]

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"))
    ld.add_action(DeclareLaunchArgument("map", description="Full path to saved map .yaml"))
    ld.add_action(DeclareLaunchArgument(
        "params_file",
        default_value="",
        description="Nav2 params file (AMCL section) used by map_server/amcl."))
    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="false"))
    ld.add_action(DeclareLaunchArgument("autostart", default_value="true"))
    ld.add_action(DeclareLaunchArgument("use_respawn", default_value="false"))
    ld.add_action(DeclareLaunchArgument("log_level", default_value="info"))
    for action in load_nodes:
        ld.add_action(action)
    return ld
