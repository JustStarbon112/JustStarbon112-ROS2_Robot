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

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(share, "config", "nav2_params.yaml"),
        description="Nav2 parameter file shared by AMCL and the navigation stack",
    )
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")
    virtual_layer_args = [
        DeclareLaunchArgument("virtual_layer", default_value="false",
                              description="ADR-051: bật plugin hình học ảo (vùng cấm/chi phí từ tool chỉnh bản đồ)"),
        DeclareLaunchArgument("virtual_layer_local", default_value="false",
                              description="ADR-051: thêm virtual layer vào local costmap"),
        DeclareLaunchArgument("virtual_forms", default_value="",
                              description="File form WKT; trống = ~/.config/mecanum_robot/virtual_layer_forms.yaml"),
        # ADR-094: opt-in. Mặc định legacy ⇒ Nav2 chạy y hệt hiện trạng.
        DeclareLaunchArgument("virtual_cost_mode", default_value="legacy",
                              description="legacy (static→virtual→inflation) hoặc independent (static→inflation→virtual)"),
        DeclareLaunchArgument("virtual_inflation_radius", default_value="0.0",
                              description="Bán kính tự decay của plugin khi cost_mode=independent (mét)"),
        DeclareLaunchArgument("virtual_cost_scaling", default_value="",
                              description="Hệ số decay riêng của virtual layer; trống = lấy từ cost profile"),
    ]
    # ADR-017: lớp 3D từ camera + LiDAR (package mecanum_ai). Mặc định TẮT ⇒ Nav2 y hệt hiện trạng.
    camera_3d_arg = DeclareLaunchArgument(
        "camera_3d", default_value="false",
        description="true: thêm VoxelLayer đọc /camera/points_3d vào local costmap",
    )
    camera_3d_map_arg = DeclareLaunchArgument(
        "camera_3d_map", default_value="",
        description="YAML map vật cản 3D đã lưu (chiếu 2D) — thêm static layer thứ hai cho global costmap",
    )
    # ADR-080: global VoxelLayer đọc cloud đã xác nhận của ADR-079. Mặc định TẮT (luật 4).
    voxel_global_arg = DeclareLaunchArgument(
        "voxel_global", default_value="false",
        description="true: thêm VoxelLayer đọc /slam/voxel_projected_cloud vào global costmap "
                    "(static → voxel → inflation; cần slam_voxel:=true)",
    )

    costmap_profile_arg = DeclareLaunchArgument(
        "costmap_profile", default_value="",
        description="File _costmap_profile.yaml (từ tool chỉnh bản đồ) — áp dụng inflation/scaling vào Nav2; trống = dùng YAML mặc định",
    )
    mppi_visualize_arg = DeclareLaunchArgument(
        "mppi_visualize", default_value="true",
        description="Bật visualization chính thức của MPPI: /trajectories và /transformed_global_plan; "
                    "không đổi critic/cost/controller và không sửa nav2_params.yaml.",
    )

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
        # ADR-044: thông số xe (tab Thông số xe ⇒ ~/.config/mecanum_robot/vehicle.yaml) ⇒ footprint, vận tốc, gia tốc Nav2.
        from mecanum_robot.nav2_vehicle import apply_vehicle_to_nav2
        params = apply_vehicle_to_nav2(params)
        profile = LaunchConfiguration("costmap_profile").perform(context).strip()
        if profile:
            from mecanum_robot.costmap_profile_loader import apply_costmap_profile
            params, _warnings = apply_costmap_profile(params, profile)
        # ADR-094 follow-up: MPPI's official visualization is launch-time only.
        # Keep nav2_params.yaml byte-identical while exposing the real
        # /transformed_global_plan Path and /trajectories MarkerArray.
        if LaunchConfiguration("mppi_visualize").perform(context).strip().lower() == "true":
            follow = (
                params.setdefault("controller_server", {})
                .setdefault("ros__parameters", {})
                .setdefault("FollowPath", {})
            )
            follow["visualize"] = True
            visualizer = follow.setdefault("TrajectoryVisualizer", {})
            visualizer.setdefault("trajectory_step", 10)
            visualizer.setdefault("time_step", 5)
        camera_3d = LaunchConfiguration("camera_3d").perform(context).lower() == "true"
        voxel_global = LaunchConfiguration("voxel_global").perform(context).lower() == "true"
        if voxel_global and not camera_3d:
            # ADR-080: cần /camera/points_3d để ADR-079 tạo cloud đã xác nhận.
            camera_3d = True
        camera_3d_map = LaunchConfiguration("camera_3d_map").perform(context).strip()
        extra_nodes = []
        if LaunchConfiguration("virtual_layer").perform(context).lower() == "true":
            # ADR-051: vùng cấm / vùng chi phí vẽ trong tool chỉnh bản đồ (plugin C++ mecanum_virtual_layer, mặc định TẮT).
            from mecanum_robot.nav2_virtual import add_virtual_layer, stable_forms_path
            forms = LaunchConfiguration("virtual_forms").perform(context).strip() or str(stable_forms_path())
            vcfg: dict = {}
            if profile:
                from mecanum_robot.costmap_profile_loader import read_cost_domains
                vcfg = read_cost_domains(profile).get("virtual", {})
            mode = LaunchConfiguration("virtual_cost_mode").perform(context).strip().lower() or str(
                vcfg.get("cost_mode") or "legacy")
            radius_cfg = LaunchConfiguration("virtual_inflation_radius").perform(context).strip()
            radius = float(radius_cfg) if radius_cfg else float(vcfg.get("inflation_radius_m") or 0.0)
            scaling_cfg = LaunchConfiguration("virtual_cost_scaling").perform(context).strip()
            scaling = float(scaling_cfg) if scaling_cfg else float(vcfg.get("cost_scaling_factor") or 10.0)
            params = add_virtual_layer(
                params,
                forms,
                local=LaunchConfiguration("virtual_layer_local").perform(context).lower() == "true",
                cost_mode=mode,
                virtual_inflation_radius=radius,
                virtual_cost_scaling_factor=scaling,
            )
        if camera_3d:
            from mecanum_robot.nav2_camera_3d import add_camera_3d_layers
            map_topic = "/map_3d_obstacles" if camera_3d_map else None
            params = add_camera_3d_layers(params, obstacles_map_topic=map_topic)
            # ADR-048: vật cản mới đã xác nhận (LiDAR + camera đối chiếu map) ⇒ planner đổi đường.
            from mecanum_robot.nav2_camera_3d import add_new_obstacle_layer
            params = add_new_obstacle_layer(params)
            if camera_3d_map:
                extra_nodes = [
                    Node(
                        package="nav2_map_server", executable="map_server", name="map_server_3d",
                        output="screen",
                        parameters=[{"yaml_filename": camera_3d_map, "topic_name": "map_3d_obstacles",
                                     "frame_id": "map",
                                     "use_sim_time": LaunchConfiguration("use_sim_time")}],
                    ),
                    Node(
                        package="nav2_lifecycle_manager", executable="lifecycle_manager",
                        name="map_3d_lifecycle_manager", output="screen",
                        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")},
                                    {"autostart": True}, {"node_names": ["map_server_3d"]}],
                    ),
                ]
        if voxel_global:
            # ADR-080: global costmap = static → voxel → inflation; inflation luôn cuối.
            from mecanum_robot.nav2_camera_3d import add_global_voxel_layer
            params = add_global_voxel_layer(params)
        handle = tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", prefix="mecanum_nav2_", suffix=".yaml", delete=False
        )
        with handle:
            yaml.safe_dump(params, handle, sort_keys=False, allow_unicode=True)
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "navigation_stack.launch.py")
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
        # collision_monitor is launched here but owned by the single
        # lifecycle_manager_navigation (navigation_stack.launch.py).  Running a
        # second lifecycle manager caused change_state races/timeouts during
        # startup; the dashboard fallback then activated controller_server
        # while the manager was still configuring it.
        ] + extra_nodes

    return LaunchDescription([
        params_arg,
        use_sim_time_arg,
        costmap_profile_arg,
        mppi_visualize_arg,
        camera_3d_arg,
        camera_3d_map_arg,
        voxel_global_arg,
        *virtual_layer_args,
        OpaqueFunction(function=include_navigation),
    ])
