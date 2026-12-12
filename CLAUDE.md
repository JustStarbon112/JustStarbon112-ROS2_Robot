# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

@AGENTS.md

> `AGENTS.md` (nạp ở trên) là cửa ngõ chung cho mọi agent và **có hiệu lực cao hơn file này**:
> luật bất biến, quy trình claim → sửa → test → `docs/CHANGELOG.md` + `docs/STATUS.md` → xoá claim →
> `tools/docs_check.sh`. File này chỉ bổ sung lệnh và bản đồ kiến trúc; không chép lại nội dung AGENTS.md.

## Lệnh

```bash
# Build (từ gốc repo, laptop Ubuntu 22.04 / ROS 2 Humble)
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mecanum_robot   # hoặc ./scripts/build.sh (build toàn bộ)
source install/setup.bash

# Test Python (pytest thuần, không cần ROS đang chạy) — chạy từ thư mục package
cd src/mecanum_robot
python3 -m pytest -q test/                                  # toàn bộ
python3 -m pytest -q test/test_kinematics.py                # một file
python3 -m pytest -q test/test_kinematics.py::test_forward_inverse_roundtrip   # một test

# Kiểm tra cú pháp tối thiểu cho file không có test
python3 -m py_compile <file.py>

# Kiểm tra bộ tài liệu phối hợp (bắt buộc PASS sau mỗi lần sửa code)
./tools/docs_check.sh            # --strict: coi cảnh báo là lỗi

# Chạy toàn hệ trên laptop (dashboard + RViz + controller/EKF)
python3 app.py                                  # MECANUM_AUTO_START_PI=0 để không tự đụng Pi
MECANUM_HARDWARE_MODE=local python3 app.py      # phần cứng cắm thẳng vào máy Ubuntu

# Deploy sang Pi rồi khởi động lại gateway
./scripts/deploy_to_pi.sh
ssh quan@192.168.137.67 'cd ~/DoAn_XeTuHanh_ROS2 && docker rm -f mecanum_hardware_gateway; ./pi/run_gateway.sh'

# Khởi động lại toàn hệ (dừng sạch rồi chạy, không build)
./run_robot.sh --stop && ./run_robot.sh --skip-build

# Đo màu costmap tĩnh so với ảnh tham chiếu (ADR-137)
python3 scripts/costmap_palette_match.py
```

SAS map editor (sửa map + xem trước costmap trước khi Nav2) là web tĩnh trong `mecanum_robot/sas_map_editor_web/`, do dashboard
phục vụ ở `127.0.0.1:8765` (`sas_map_editor.py`; mở bằng nút SAS trong tab Bản đồ). Sửa file web ⇒ cập nhật `SHA256SUMS` +
`PATCH_NOTES.md` cạnh đó (test khoá hash). Test JS chạy bằng Node trong pytest; một số test dùng Chrome headless.

Bảng màu costmap có **một nguồn hai bản**: `sas_map_editor_web/pre_nav_palette.js` (SAS) ↔ `costmap_palette.py` (RViz qua
`costmap_visualizer`). Đổi một bên phải đổi bên kia — test khoá trùng từng byte.

Firmware có test C++ riêng ở `firmware/tests/` (stub trong `firmware/tests/stubs`); xem `firmware/README.md`.

Mọi lệnh `ros2` thủ công trên laptop phải dùng cùng môi trường DDS với `app.py`, nếu không sẽ
không thấy topic của Pi:

```bash
export ROS_DOMAIN_ID=17 ROS_LOCALHOST_ONLY=0
export ROS_DISCOVERY_SERVER=10.200.0.1:11812
export ROS_SUPER_CLIENT=TRUE   # thiếu biến này thì `ros2 topic list` rỗng (ADR-012)
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/fastdds/laptop.xml"
```

## Kiến trúc tổng thể

Một ROS 2 package Python duy nhất: `src/mecanum_robot` (ament_python). Node được khai báo
trong `setup.py` → `console_scripts`; cùng một codebase chạy ở hai nơi khác nhau:

**Pi (trong Docker `mecanum_hardware_gateway`, build từ `pi/Dockerfile`, chạy bằng `pi/run_gateway.sh`)**
— `launch/robot.launch.py`, đọc `config/robot.yaml` (mount vào `/robot_config/robot.yaml`):
- `hardware_bridge.py` — cầu ROS ↔ serial JSON cho ESP32 (USB) và STM32 (UART GPIO); tự dò baud,
  watchdog telemetry, phục hồi UART. Định dạng frame nằm ở `PROTOCOL.md` và `mecanum_robot/protocol.py`.
- `icm20948_node.py` (IMU), `sllidar_node` + `scan_throttle.py` (`/scan_full` → `/scan`), `camera_node.py`
  (mặc định tắt), `mit_control_server.py` (cầu cho app MIT App Inventor — các file `*.aia` ở gốc repo).

**Laptop (WSL2)** — `app.py` gốc chỉ là launcher: giữ file lock (chỉ một instance), dựng tunnel tới Pi,
chờ Fast DDS Discovery Server, rồi `ros2 run mecanum_robot dashboard`
(= `mecanum_robot/app.py`). App này chọn launch file
(`system`/`local`/`desktop`/`laptop.launch.py`) tuỳ chế độ, và `dashboard.py` (PyQt5, rất lớn)
bật/tắt các launch con theo yêu cầu người dùng: `slam.launch.py`, `localization.launch.py`,
`navigation.launch.py`, `joy_laptop.launch.py`.
- `launch/state_estimation.launch.py`: `tunnel_watchdog` → `controller` (`laptop_controller.py`) →
  `imu_timestamp_sync` → Madgwick → `robot_localization` EKF (`config/ekf.yaml`).
- `laptop_controller.py` là **điểm duy nhất** phát lệnh motor: nhận `/robot/command` (JSON), arbiter
  mode, motion guard, PID/trim bánh, tính odometry. Logic thuần (testable) tách ra các module
  `control_logic.py`, `kinematics.py`, `drive_correction.py`, `motion_validator.py`, `encoder_*.py`,
  `wheel_pid_store.py`, `wheel_trim_store.py`, `motor_polarity_store.py` — test tương ứng trong `test/`.
- Nav2 dùng MPPI + behavior tree tùy biến trong `behavior_trees/`; tham số ở `config/nav2_params.yaml`,
  `config/collision_monitor_params.yaml`, `config/slam_toolbox.yaml`.

**MCU**: STM32 giữ PID tốc độ motor + watchdog; ESP32 (`firmware/ESP32_IO_BRIDGE_V4`) giữ encoder,
ultrasonic, servo và quyết định dừng khẩn. Pi chỉ chuyển tiếp — không đưa logic điều khiển lên Pi.

**Mạng**: DDS đi qua SSH TUN `tun0` (laptop `10.200.0.1` ⇄ Pi `10.200.0.2`) với Discovery Server
trên laptop (`fastdds-discovery.service`); không dùng multicast. Chi tiết và khắc phục: `tools/TUNNEL.md`,
unit systemd trong `tools/systemd/`.

## Lưu ý khi sửa

- Cấu hình hiệu chuẩn người dùng lưu ngoài repo ở `~/.config/mecanum_robot/` (vd. `wheel_pid.json`);
  đừng hard-code giá trị đã hiệu chuẩn vào source.
- `encoder_polarity` của controller và relay Pi phải là `[1,1,1,1]` (ESP32 đã chuẩn hoá chiều encoder).
- Không tự restart gateway/`hardware_bridge` khi robot đang được dùng: thao tác đó reset UART ESP32
  và gửi STOP/PID mặc định tới STM32.
- Các script trong `scripts/calibrate_*`, `scripts/test_mecanum_8_directions*.py` phát lệnh thẳng
  xuống STM32 — chỉ chạy khi robot được kê bánh rời sàn và `app.py` đã tắt.
- `dashboard.py.patch.py`, `dashboard_patch*.py` là file vá tạm, không phải module được dùng.
