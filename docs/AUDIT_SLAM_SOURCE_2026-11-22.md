# AUDIT NGUỒN SLAM / LiDAR / TF — 2026-11-22

> Công cụ: `tools/audit_slam_source.py` — CHỈ ĐỌC. Không tham số SLAM/launch/URDF nào bị đổi.

## 1. File đã audit

- `slam_toolbox`: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/config/slam_toolbox.yaml`
- `robot`: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/config/robot.yaml`
- `slam_launch`: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/launch/slam.launch.py`
- `mapping_launch`: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/launch/mapping.launch.py`
- `state_launch`: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/launch/state_estimation.launch.py`
- `urdf`: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/urdf/mecanum_robot.urdf.xacro`
- `map`: `/home/minhquan/maps/quan_map_normalized.yaml`

## 2. Tham số SLAM Toolbox (trích)

- `ceres_linear_solver`: `SPARSE_NORMAL_CHOLESKY`
- `coarse_angle_resolution`: `0.0349`
- `correlation_search_space_resolution`: `0.01`
- `distance_variance_penalty`: `0.5`
- `do_loop_closing`: `True`
- `link_match_minimum_response_fine`: `0.1`
- `link_scan_maximum_distance`: `1.5`
- `loop_match_maximum_variance_coarse`: `3.0`
- `loop_match_minimum_chain_size`: `10`
- `loop_match_minimum_response_coarse`: `0.35`
- `loop_match_minimum_response_fine`: `0.45`
- `loop_search_maximum_distance`: `3.0`
- `loop_search_space_dimension`: `8.0`
- `loop_search_space_resolution`: `0.05`
- `loop_search_space_smear_deviation`: `0.03`
- `map_frame`: `map`
- `map_update_interval`: `1.0`
- `max_laser_range`: `12.0`
- `min_laser_range`: `0.1`
- `minimum_distance_penalty`: `0.5`
- `minimum_time_interval`: `0.1`
- `minimum_travel_distance`: `0.1`
- `mode`: `mapping`
- `resolution`: `0.05`
- `scan_buffer_maximum_scan_distance`: `10.0`
- `scan_buffer_size`: `10`
- `scan_queue_size`: `3`
- `scan_topic`: `/scan/local`
- `solver_plugin`: `solver_plugins::CeresSolver`
- `throttle_scans`: `1`
- `transform_publish_period`: `0.025`
- `transform_timeout`: `0.5`
- `use_scan_barycenter`: `True`
- `use_scan_matching`: `True`

## 3. Bằng chứng launch

- 21: """Tham số slam_toolbox để nạp pose graph cũ tại ``map_start_pose``; rỗng ⇒ map mới."""
- 34: params = [os.path.join(share, "config", "slam_toolbox.yaml")]
- 39: return [Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
- 66: description="Serialized slam_toolbox pose graph basename for continued mapping",
- 74: package="slam_toolbox",
- 75: executable="async_slam_toolbox_node",
- 76: name="slam_toolbox",
- 78: os.path.join(share, "config", "slam_toolbox.yaml"),
- 187: remappings=[
- 196: package="robot_localization",
- 201: remappings=[("odometry/filtered", "/odom")],

## 4. Chuỗi TF (URDF)

- 54: <link name="base_footprint"/>
- 55: <joint name="base_footprint_joint" type="fixed">
- 56: <parent link="base_footprint"/>
- 61: <link name="base_link"/>
- 150: <!-- Axle centre: base_footprint is 65 mm above the ground and wheel
- 172: <link name="laser">
- 202: <joint name="laser_joint" type="fixed">

## 5. LiDAR trong robot.yaml

- `hardware_bridge.ros__parameters.baud`: `0`
- `hardware_bridge.ros__parameters.esp32_baud`: `921600`
- `hardware_bridge.ros__parameters.esp32_port`: `/dev/robot_esp32`
- `hardware_bridge.ros__parameters.lidar_yaw_offset_deg`: `180.0`
- `hardware_bridge.ros__parameters.stm32_baud`: `115200`
- `hardware_bridge.ros__parameters.stm32_port`: `/dev/serial0`
- `robot_controller.ros__parameters.lidar_yaw_offset_deg`: `180.0`
- `robot_controller.ros__parameters.nav_scan_timeout_s`: `0.75`
- `robot_controller.ros__parameters.scan_kalman_enabled`: `True`
- `robot_controller.ros__parameters.scan_kalman_innovation_gate_m`: `0.3`
- `robot_controller.ros__parameters.scan_kalman_measurement_variance`: `0.01`
- `robot_controller.ros__parameters.scan_kalman_process_variance`: `0.02`
- `robot_controller.ros__parameters.scan_kalman_reset_after_s`: `0.5`
- `scan_throttle.ros__parameters.decimate`: `2`
- `scan_throttle.ros__parameters.rate_hz`: `7.0`
- `slam_toolbox.ros__parameters.max_laser_distance`: `8.0`

## 6. Map đang dùng

- `free_thresh`: `0.196`
- `image`: `quan_map_normalized.pgm`
- `mode`: `trinary`
- `negate`: `0`
- `occupied_thresh`: `0.65`
- `origin`: `[-0.881, -1.35, 0]`
- `resolution`: `0.0125`

## 7. Độ dày tường đo trực tiếp trên map thật

- độ dày tường trung vị 0.075 m · p90 0.080 m · max 0.160 m · long_wall 2 near_wall 1 obstacle 1 solid 1
- summary: `{"long_wall_median_m": 0.075, "long_wall_p90_m": 0.07992, "long_wall_max_m": 0.15992, "overlap_pairs": 0, "component_count": 5}`

## 8. Rosbag / phát lại

- Không tìm thấy rosbag/mcap/db3 — KHÔNG thể so sánh map trước/sau theo bag.

## 10. Kết luận

- Tham số SLAM bị đổi bởi audit: **False**
- Median tường map: **0.075 m** (target 0.03 m)
- Map thật có median tường 0.075 m > target 0.03 m ở resolution 0.0125 m/px. Đây là bằng chứng về KẾT QUẢ occupancy, KHÔNG phải bằng chứng tham số SLAM nào gây ra. Không có rosbag ⇒ không phát lại được scan/odom để quy lỗi cho scan matching, TF hay Map Saver thresholds.

**Khuyến nghị:** Giữ nguyên tham số SLAM. Sửa geometry bằng pipeline làm sạch có guardrail (map_quality + wall_thickness) trên map gốc; chỉ đổi SLAM khi có rosbag hoặc số đo scan/TF trực tiếp cho thấy lỗi nguồn.
