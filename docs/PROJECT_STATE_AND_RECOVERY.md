# Trạng thái dự án và hướng dẫn khôi phục

> **Agent: đọc [`AGENTS.md`](../AGENTS.md) và [`docs/STATUS.md`](STATUS.md) trước.**
> File này là tài liệu kỹ thuật sâu (Tier 2) — chỉ cập nhật khi thay đổi cơ chế an toàn,
> PID, arbiter, watchdog hoặc TF tree. Trạng thái ngắn gọn nằm ở `docs/STATUS.md`.

## Cây TF LiDAR/camera theo số đo thật — 2026-11-15 (ADR-018/019)

- `laser_joint` z = 0.185 (giữa khe quét, đo 250 mm từ sàn; trước 0.1800506 CAD). Nắp C1 cao hơn frame 10 mm.
- `camera_link` luôn có (tâm quang học, cha `base_link`): xyz 0.1766 0 0.140, rpy 0 0 0.14415, con
  `camera_optical_frame`. Thân camera đen (`meshes/camera_cad.stl`). Tắt: `MECANUM_CAMERA_TF=0` hoặc `camera_tf:=false`.
- Kiểm: `ros2 run tf2_ros tf2_echo laser camera_link` → [0.074, 0.000, −0.045].

## PID bánh và trim — 2026-11-14 (ADR-015)

- `wheel_pid.json`: mọi bánh `kp=0.5, ki=2.0, kd=0`, trim `[0,0,0,0]` (cũ: kp 0.7, ki 0, trim −84/−74/−66/−84;
  bản sao `~/.config/mecanum_robot/wheel_pid.json.bak-2026-11-14`). Mặc định `wheel_pid_store.py` cùng giá trị.
- Lý do: không có Ki, bánh chỉ đạt ~30 % lệnh ở 35 RPM và săn ở tốc độ thấp khi lùi; trim âm lớn đẩy PWM
  dưới ngưỡng khởi động. Có Ki: ±2 % ở 20–60 RPM, PWM σ ≤ 4. Firmware tự xả tích phân khi target = 0.
- Không đổi watchdog, arbiter, motion guard, giới hạn tốc độ (`max_motor_rpm` 60) hay chiều encoder.
- Khôi phục cấu hình cũ: chép file `.bak` về `wheel_pid.json` rồi khởi động lại `app.py`.

## Hiển thị TF IMU trong RViz — 2026-11-01

- URDF/Xacro đã có `imu_link` nối fixed từ `base_link` bằng `imu_joint`, tại
  vị trí `(0, 0.138 m)` theo trục Z. IMU publish `frame_id: imu_link`; do đó
  frame có trong mô hình và đúng tên với topic.
- Lý do không thấy trục IMU trong RViz là hai cấu hình TF của SLAM và Nav2 đều
  đặt `imu_link: Value: false`. Đã bật frame ở cả hai cấu hình; `Show Names`
  vẫn false nên không tạo thêm nhãn chữ trên màn hình.
- Đây là kiểm tra cấu hình URDF/RViz. Không có RViz đang chạy để xác nhận hiển
  thị runtime; cần nạp lại cấu hình/mở lại cửa sổ RViz để thấy thay đổi.

## Chuẩn hóa timestamp IMU qua tunnel — 2026-11-01

- Kiểm tra read-only giữa lệnh `date` trên laptop và Pi cho thấy đồng hồ Pi
  nhanh hơn laptop khoảng 2.5–2.8 giây; Pi báo `NTPSynchronized=yes`. Sai lệch
  này đủ để IMU từ Pi mang timestamp tương lai khi được EKF trên laptop xử lý.
- Đã thêm node laptop `imu_timestamp_sync`: giữ nguyên `/imu/data_raw` nguồn,
  phát bản sao `/imu/data_raw_local` với timestamp thời điểm nhận trên laptop,
  dùng QoS sensor depth 1; Madgwick chuyển sang nhận topic local này. Node log
  offset nguồn/laptop để tiếp tục giám sát. Frame ID, vector và calibration
  không đổi.
- Đây là chống lệch clock cho luồng filter, không thay thế NTP. Đã build package;
  thay đổi cần khởi chạy lại laptop nodes. Độ trễ vận chuyển IMU thực tế chưa
  được đo trong lượt này vì app/controller không chạy ở laptop lúc kiểm tra.

## Rà soát pipeline scan, IMU, EKF và Nav2 — 2026-11-01

- LiDAR: Pi phát `/scan_full`; `scan_throttle` dùng token bucket để đạt trung bình
  mục tiêu 7 Hz từ nguồn 10 Hz và decimate 2 tia
  liền kề; laptop làm sạch tia nhiễu đơn lẻ, đóng dấu scan theo đồng hồ laptop,
  chỉ phát `/scan/local` khi TF `odom → laser` khớp. SLAM Toolbox, AMCL,
  costmap và Collision Monitor cùng dùng `/scan/local`. Bộ lọc Kalman theo tia
  chỉ làm mượt khi robot đứng yên; khi robot chạy nó reset để tránh làm nhòe
  cạnh vật cản do mỗi tia cùng chỉ số quét sang vị trí khác. Đây là thiết kế
  có chủ ý, không phải Kalman bị bỏ khỏi luồng. 7 Hz là mục tiêu trung bình;
  phải đo lại `/scan_full` và `/scan/local` sau deploy. Throttle cập nhật
  `scan_time` theo khoảng cách thực tế giữa các scan
  được phát, giữ thời gian thu nhận từng tia trong `time_increment`, và cập nhật
  `angle_max` sau decimation. QoS cảm biến và hàng đợi scan vẫn giữ depth 1 để
  bỏ dữ liệu cũ.
- IMU: ICM-20948 được hiệu chuẩn gyro khi robot đứng yên (300 mẫu ở 25 Hz),
  lọc thông thấp và deadband trước `/imu/data_raw`; node laptop chuẩn hóa bản
  sao `/imu/data_raw_local` theo đồng hồ nhận trước khi Madgwick tạo `/imu/data`.
  Controller giữ gyro yaw rate ở 0 nếu encoder mất freshness và phát `/imu/ekf`.
  Pipeline hiện không dùng từ kế làm heading tuyệt đối; yaw dài hạn vẫn cần
  scan matching của SLAM hoặc AMCL.
- EKF: `two_d_mode`, 10 Hz (từ 2026-11-25 01:15; trước đó 20 Hz nhưng laptop bị
  `Failed to meet update rate` 50–78 ms), nhận `vx/vy` và yaw rate từ encoder `/odom_raw`,
  đồng thời nhận gyro Z đã lọc từ `/imu/ekf`. Pose tích phân và gia tốc thô
  không được fuse. README cũ ghi yaw chỉ lấy từ IMU là không chính xác; đã sửa
  để khớp `ekf.yaml`.
- Nav2: cả local/global costmap và Collision Monitor nhận cùng scan đã xử lý.
  Footprint hiện khai báo cố định 0.40 × 0.30 m ở `nav2_params.yaml`; đây là
  phần dư an toàn quanh chassis CAD 0.36 × 0.26 m, không tự đồng bộ từ tab
  Thông số xe.
- Baud theo source: ESP32 921600 baud; STM32 UART 115200 baud; LiDAR C1 460800
  baud; IMU dùng I2C-1 địa chỉ `0x68`, không có baud serial. Các giá trị khớp
  giữa cấu hình laptop/Pi và firmware trong workspace; trạng thái firmware
  đang nạp trên board cần telemetry runtime để xác nhận.
- Giới hạn xác minh lượt này: không có tiến trình `app.py`, controller, EKF,
  IMU filter, SLAM/Nav2 hoặc RViz trong danh sách process tại lúc rà soát. Vì
  vậy chưa thể xác nhận ESP32/STM32/IMU đang online hay đo tần số/jitter topic
  trực tiếp. Không thay hệ số lọc/EKF chỉ dựa trên source; cần log runtime
  `/scan/local`, `/odom_raw`, `/odom`, `/imu/data_raw`, `/imu/data` và TF để
  phân biệt lỗi cảm biến, timestamp, calibration hay trượt bánh.

### Gateway Pi sau khi đồng bộ throttle — 2026-11-01

- Đồng bộ đúng một file `scan_throttle.py`, chỉnh riêng `scan_throttle.rate_hz`
  trong cấu hình Pi thành 7.0, build lại Docker image và khởi động lại gateway.
  Không dùng `rsync --delete`; các file cấu hình phần cứng khác được giữ nguyên.
- Log khởi động xác nhận LiDAR C1 health OK và Standard mode 10 Hz; throttle
  khởi chạy với `rate=7.0Hz decimate=2`. Đo topic sau khởi động cho thấy `/scan`
  trung bình 6.94–7.07 Hz, khoảng cách mẫu 0.097–0.203 s. `/imu/data_raw` đạt
  25 Hz, độ lệch chuẩn khoảng 0.0005 s. Trạng thái gateway báo
  `esp32_connected=true`, `stm32_connected=true`, tuổi telemetry lần lượt 0.02
  và 0.28 s, `lidar_age_s=0.172`; firmware ESP32 `IO_BRIDGE_V4_RT`, baud 921600,
  STM32 baud 115200. File YAML được ROS parse và các node khởi động bình thường.
- Dashboard chỉ cho bắt đầu SLAM khi scan LiDAR gần đây đã qua kiểm tra exact-time
  TF `odom → laser` và được phát trên `/scan/local` (tuổi dưới 0.75 s), đồng thời
  IMU mới hơn 0.5 s và encoder/STM32 sẵn sàng.
- Chạy app.py ngắn sau khi gateway ổn định: app nhận `/robot/hardware/status` và
  thấy subscriber STM32 qua Fast DDS; controller khóa đủ chiều encoder, Madgwick
  nhận IMU đầu tiên, URDF phát đủ frame đến `laser`. Đo laptop: `/odom_raw` ~19.3
  Hz, `/odom` ~18.1 Hz, `/scan/local` ~6.86–7.01 Hz; graph có `/imu/data`, `/tf`
  và `/tf_static`. Các tia đầu lúc khởi động được bỏ khi odom TF chưa kịp có dữ
  liệu; dashboard readiness yêu cầu scan mới qua TF trước khi bật SLAM.
- Sửa thêm stamp `/scan/visual`: lùi 100 ms từ mẫu EKF mới nhất nằm trong TF
  buffer; nếu odom tạm thời cũ thì giữ stamp scan gốc đã được xác nhận TF. Scan
  `/scan/local` cho SLAM/Nav2 không bị đổi timestamp bởi sửa này. Build laptop
  thành công sau sửa; lượt chạy ngắn không còn log extrapolation tương lai.

## RViz LaserScan MessageFilter queue — 2026-11-01

Log `Message Filter dropping message ... queue is full` xác nhận RViz đang nhận
scan nhưng không lấy được transform cần thiết kịp trước khi hàng đợi LaserScan
đầy. Bản sửa giữ nguyên timestamp acquisition của `/scan/local` cho SLAM/Nav2,
nhưng đóng dấu bản `/scan/visual` dùng riêng cho RViz lùi 100 ms từ timestamp
odometry EKF mới nhất đã phát. Nếu odometry tạm thời cũ, bản hiển thị giữ stamp
scan gốc đã qua xác nhận TF, không dùng wall-clock tương lai. Điều này tránh
RViz yêu cầu transform trong tương lai khi TF chậm một vài chu kỳ controller;
không làm thay đổi timing scan cho điều hướng. Hàng đợi hai LaserScan display
tăng lên 50 để hấp thụ jitter ngắn.

## Kiểm tra phần cứng từ xa mới nhất — 2026-10-31

Đã cập nhật Pi để đợi boot, dò baud ESP32 `921600/115200/460800/230400` và tự
phục hồi riêng UART sau 8 giây không có telemetry hợp lệ (gửi STOP STM32 trước,
giới hạn phục hồi 30 giây/lần). Baud được khóa chỉ sau frame JSON `src=esp32`.
Sau build/restart, status ở hai lần đọc cách nhau 20 giây xác nhận ESP32
connected=true, baud 921600, firmware `IO_BRIDGE_V4_RT`, age khoảng 20 ms,
`esp32_uart_recovery_count=0`; STM32 cũng online. Gateway đang chạy bản này.
Thiết bị USB vẫn ánh xạ `/dev/robot_esp32` → `/dev/ttyUSB1`, CP2102 serial `0001`.
Tự phục hồi phần mềm không thể sửa lỗi nguồn/cáp/board vật lý.

**Kiểm tra mã nguồn:** 2026-10-30. Đây là tài liệu đối chiếu với workspace đang có
trên máy Ubuntu/WSL tại thời điểm ghi. Trạng thái thiết bị thật, firmware đã nạp,
dịch vụ systemd và map ở máy khác phải được xác minh lại khi phục hồi.

Đọc tài liệu này trước khi sửa lớn, cài lại máy, triển khai sang Pi hoặc khôi phục
từ bản sao lưu. `README.md` là hướng dẫn bắt đầu; tài liệu này là danh mục những gì
phải giữ và những điểm có thể xung đột. Các báo cáo ngày 2026-10-19/20/22/24 là
ảnh chụp lịch sử, không tự động phản ánh cấu hình hiện tại.

## Tình trạng bảo toàn dữ liệu

Ở lần kiểm tra này thư mục dự án **không có thư mục `.git`**. Do đó chưa có lịch sử
commit hay remote Git để quay lại khi file bị ghi đè. `build/`, `install/`, `log/`
không được Git theo dõi và có thể tạo lại; chúng không thay thế bản sao lưu.

Các dữ liệu quan trọng nằm ngoài source tree:

| Dữ liệu | Vị trí mặc định | Vai trò |
|---|---|---|
| Bản đồ SLAM (YAML + PGM), route graph, route/destination | `~/maps/` | Map Nav2, tuyến và đích đã lưu; phải sao lưu cùng thư mục |
| CPR encoder, PID bánh, chiều motor, trim | `~/.config/mecanum_robot/` | Hiệu chuẩn thật của FL/FR/RL/RR |
| Cấu hình mạng/Discovery Server/tunnel trên Pi và WSL | `tools/systemd/`, `tools/fastdds/` trong repo; bản cài thực tế ở `/etc/systemd/`, `/usr/local/` và máy Pi | Bản trong repo là nguồn để cài lại; trạng thái systemd cài thực tế cần tái triển khai |
| Firmware nạp trên vi điều khiển | Không thể suy ra chỉ từ source | Giữ source `.ino`, nhưng sau khôi phục phải xác nhận phiên bản firmware telemetry |
| Cấu hình hệ thống Pi, serial/I2C, udev | `pi/`, `src/mecanum_robot/config/` và cấu hình thực tế trên Pi | Cài lại theo script, không chỉ chép workspace |

Trong package còn có các file `dashboard_patch*.py` và `dashboard.py.patch.py`.
Chúng là bản nháp/patch rời, không phải entrypoint dashboard đang được cài; không
xóa khi dọn dự án trước khi kiểm tra nội dung, nhưng không dùng chúng thay cho
`dashboard.py`.

Sao lưu source, map và hiệu chuẩn về một ổ/đám mây khác với ổ WSL. Ví dụ Windows
OneDrive (đổi đường dẫn nếu máy khác):

```bash
backup_dir="/mnt/c/Users/Admin/OneDrive/RobotBackups"
mkdir -p "$backup_dir"
stamp="$(date +%Y%m%d-%H%M%S)"
tar -czf "$backup_dir/DoAn_XeTuHanh_ROS2-$stamp.tar.gz" \
  --exclude='DoAn_XeTuHanh_ROS2/build' \
  --exclude='DoAn_XeTuHanh_ROS2/install' \
  --exclude='DoAn_XeTuHanh_ROS2/log' \
  --exclude='*/__pycache__' \
  -C /home/minhquan DoAn_XeTuHanh_ROS2
tar -czf "$backup_dir/robot-user-data-$stamp.tar.gz" \
  -C /home/minhquan maps .config/mecanum_robot
```

Thực hiện thêm một bản trên ổ cứng ngoài hoặc máy khác. Sau khi tạo, kiểm tra file
archive bằng `tar -tzf <archive>` và thử giải nén một bản vào thư mục tạm. OneDrive
trên cùng máy giúp chống lỗi workspace/WSL, nhưng không thay cho bản sao ngoại tuyến.
Không đưa `build/install/log` vào nguồn chuẩn; chúng có thể chứa dung lượng lớn và
được dựng lại bằng các lệnh dưới đây.

## Kiến trúc hiện có

Repo hiện có **một entrypoint gốc `app.py`**. `app2.py` và `app3.py` được nhắc trong
một số ghi chú cũ nhưng không có trong workspace đã rà soát; không dùng hướng dẫn
hai app đó để khôi phục bản này.

```text
Ubuntu/WSL laptop: app.py + PyQt dashboard + controller + EKF + RViz 2D/3D
        │ ROS 2 Humble, DDS domain 17; WSL đi qua SSH TUN + Fast DDS Discovery Server
        ▼
Raspberry Pi: Docker gateway I/O (serial, LiDAR, I2C IMU); không lập kế hoạch
   ├─ USB serial ↔ ESP32 (encoder/siêu âm/servo, liên khóa an toàn)
   ├─ GPIO UART ↔ STM32 (4 driver motor, PID tốc độ, watchdog)
   ├─ I2C-1 ↔ ICM-20948 (địa chỉ 0x68 nếu AD0 nối GND)
   └─ USB ↔ SLAMTEC C1 LiDAR
```

Laptop sở hữu thuật toán điều khiển mecanum, odometry encoder, Madgwick/EKF,
SLAM, AMCL, Nav2 và dashboard. Pi chỉ thu/phát dữ liệu phần cứng và truyền cờ an
toàn; firmware ESP32/STM32 vẫn giữ liên khóa/dừng và vòng PID/watchdog thời gian
thực. Camera Pi tắt mặc định trong `robot.launch.py` (`camera:=false`).

### Luồng ROS chính

| Luồng | Nguồn → topic | Người tiêu thụ / ghi chú |
|---|---|---|
| LiDAR | Pi `/scan_full` → `scan_throttle` → `/scan` → laptop `/scan/local` | `/scan/local` được đóng dấu thời gian laptop; AMCL, SLAM và costmap dùng topic này |
| IMU | ICM-20948 `/imu/data_raw` → laptop `/imu/data_raw_local` → Madgwick `/imu/data` → controller `/imu/ekf` | Bản gốc giữ để chẩn đoán; bản local được đóng dấu theo giờ nhận trên laptop; EKF fuse gyro yaw rate, không có heading từ kế tuyệt đối |
| Encoder/odom | ESP32 raw → `robot_controller` `/odom_raw` → EKF `/odom` | EKF là publisher `odom→base_footprint` |
| Định vị | SLAM Toolbox **hoặc** AMCL phát `map→odom` | Không chạy đồng thời hai nguồn này |
| Điều khiển | Nav2 `/cmd_vel_safe`, manual `/cmd_vel_teleop`, MIT App Inventor `/cmd_vel_mit`, trợ lý AI `/cmd_vel_nl` → `laptop_controller` | Topic riêng cho từng mode; controller là cổng duy nhất kiểm tra STOP/MANUAL/MIT/AUTO/NAV/NL trước khi phát lệnh bánh (NL = cổng an toàn MANUAL, ADR-030) |
| Lệnh phần cứng | Controller `/robot/bridge/{esp32,stm32}/tx` | Đưa lệnh qua `/robot/command`; tránh publisher thứ hai trực tiếp vào TX |
| Hiển thị map | `/map/visual_markers`, `/scan/visual`, `/global_costmap/costmap_visual`, `/local_costmap/costmap_visual` | MarkerArray thay snapshot occupancy cũ; costmap: `costmap_render`/`MECANUM_COSTMAP_RENDER` = auto — llvmpipe ⇒ node `costmap_visualizer` vẽ global costmap bằng texture PNG trên quad `MESH_RESOURCE` (ADR-026), local chỉ vật cản mới, nền map trơn `/map/visual_mesh`; GPU ⇒ display Map gốc từ relay `/…/costmap_visual`; cloud `/…/visual_cloud` chỉ khi ép (ADR-023) |
| Hạt AMCL | AMCL `/particle_cloud` | Cấu hình 2D mapping và Nav2 đều có lớp AMCL particles; cần AMCL thực sự publish và RViz dùng đúng profile/frame |

Frames quan trọng: `map → odom → base_footprint → base_link`; sensor frame là
`laser` và `imu_link`. EKF chỉ quản lý `odom→base_footprint`; chỉ SLAM hoặc AMCL
quản lý `map→odom`. Không thêm EKF thứ hai, robot_state_publisher thứ hai hoặc
SLAM/AMCL song song.

**Đồng bộ thời gian SLAM:** `slam_toolbox.yaml` dùng `transform_timeout: 0.2`
giây (giá trị chuẩn Humble). Đo trực tiếp khi SLAM hoạt động cho thấy scan và
`odom→base_footprint` chỉ trễ khoảng 0,15–0,25 giây, nhưng cấu hình cũ
`transform_timeout: 1.5` làm `map→odom` mang timestamp khoảng 1,1–1,3 giây
trong tương lai. Loại lệch này khiến RViz/Nav2 nội suy pose sai hoặc báo
extrapolation. Thay đổi cấu hình có hiệu lực sau khi dừng và bật lại SLAM; không
cần restart Pi hoặc đổi đồng hồ hệ thống.

### Tránh map bị vẽ chồng trong RViz

`/map/visual_markers` vẽ mỗi occupancy grid bằng hai Marker `CUBE_LIST` (ô trống
đã biết và ô bị chiếm). Cùng namespace/id được cập nhật lại ở mỗi snapshot nên
RViz thay map cũ thay vì giữ nhiều đám mây điểm full-map theo thời gian decay.
Không bật thêm một lớp cũ `/map/visual_cloud` đồng thời với marker map. Điều này
sửa phần hiển thị; độ đúng vị trí robot vẫn cần kiểm tra live `/odom`, `/tf`,
`/scan/local`, encoder và IMU trong phiên chạy thực tế.

Costmap Nav2 hiển thị bằng display Map gốc từ topic relay `/…/costmap_visual`
(ADR-023; global costmap chỉ gồm static + inflation nên đứng yên). Cloud PointCloud2 cũ
là lớp mặc định khi RViz vẽ bằng llvmpipe (`costmap_render:=auto`) và có heartbeat để RViz không nhấp nháy. Khi chuyển sang SLAM, dashboard gửi lệnh ẩn và controller
phát snapshot rỗng để xóa lớp costmap cũ; nếu luồng costmap mất quá 2,5 giây,
snapshot cũng tự hết hạn thay vì tiếp tục được heartbeat chồng lên map SLAM.
Timeout 2,5 giây lớn hơn chu kỳ costmap toàn cục 1 Hz và cục bộ 2 Hz.

## Chức năng và nơi cấu hình

- **Dashboard:** `src/mecanum_robot/mecanum_robot/dashboard.py`; các tab điều khiển,
  camera, encoder, cấu hình xe, PID/cảm biến và SLAM/Nav2.
- **LabVIEW:** đã gỡ khỏi dự án (tab, ROS bridge, launch, entry point, Pi proxy,
  tools và tài liệu tích hợp). Không còn kênh TCP/telemetry LabVIEW.
- **Kiểm thử chuyển động:** tab trong dashboard dùng Nav2 `NavigateToPose`,
  AMCL/map pose, `/odom`, `/scan/local` và các điểm đến của bản đồ chuẩn hóa.
  Không dùng AI/YOLO/Qwen để tính số liệu; không xuất CSV.
- **Đích Nav2 trong dashboard:** tab Bản đồ–Điều hướng giữ các ô nhập một goal,
  nút gửi đích/huỷ đích và đặt pose AMCL. Đã gỡ bảng “Tuyến nhiều điểm” cùng các
  nút lưu/nạp/chạy Navigate Through Poses theo yêu cầu; chuẩn hóa bản đồ trong app
  và đặt goal đơn lẻ là quy trình hiện dùng. Chuẩn hóa map vẫn do app thực hiện khi lưu SLAM.
- **Map chuẩn hóa / Pre-Nav Editor:** GUI Route Tool riêng đã bị gỡ 2026-11-30 (ADR-092);
  không còn console script `route_tool`, cờ `--route-tool`, hay bản nháp scratch. Từ ADR-094
  Phase 5, tab `SLAM && Nav2` đã bị xoá; nhóm SAS trong tab Bản đồ & Điều hướng có combo map
  `~/maps`, **Tải lại**, **Mở SAS với map này** (truyền `?load=`) và **Chọn làm AMCL/Nav2**.
  SAS giữ bản web tĩnh offline (10 primitive, 4 kênh, undo/redo, project, export) và thêm 6
  preview + Hiện/Ẩn costmap + 7 op làm sạch + Costmap Settings + Virtual Editor + **SAVE ALL**
  8 artifact vào thư mục mới. Không còn `QFileDialog` cho map đã lưu; API localhost chỉ đọc,
  chặn traversal/symlink. Save All không ghi đè/không tự apply. Keep-out chỉ được lưu cạnh map,
  Nav2 chưa dùng filter. Costmap Studio vẫn giữ để xem costmap. Palette/band preview SAS
  đã chốt tại [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](SAS_COSTMAP_PREVIEW_SPEC.md);
  đây là baseline hiển thị, không phải palette RViz.
- **Gộp 3D→2D khi lưu map SLAM (ADR-079, 2026-11-28):** mặc định TẮT. Bật bằng
  `./run_robot.sh --slam-voxel --mapping`, `MECANUM_SLAM_VOXEL=1` hoặc
  `ros2 launch mecanum_ai camera_3d.launch.py slam_voxel:=true`; từ ADR-094 Phase 5 (tab
  `SLAM & Nav2` đã bỏ) chính flag/env này quyết định bake lúc bấm Lưu. Node `slam_voxel_fusion` phát
  `/slam/voxel_projected_map` (latched) + markers, dùng `/map`, `/scan/local`,
  `/camera/points_3d`, `/scene`, `/imu/data`, `/odom` và TF `map→base_link` do SLAM chủ.
  Khi tick, dashboard gọi `map_saver_cli -t /slam/voxel_projected_map -f <name>_voxel` rồi
  normalize; file mới `<name>_voxel_normalized_4x.yaml/.pgm` không ghi đè map gốc, không tự
  nạp AMCL/Nav2, không goal/`cmd_vel`. Soft claim Rule 6 vẫn giữ: chỉ một chủ `map→odom`.
  Module dùng chung `map_cleanup.py` và `map_normalizer.py` vẫn xử lý occupancy trinary theo
  quy trình lưu map. Bộ chuẩn hóa
  hiện không xóa đốm occupied rời rạc; map nhiễu từ SLAM cần xử lý ở scan/pose.
 - **Global VoxelLayer từ cloud đã xác nhận (ADR-080, 2026-11-28):** opt-in RIÊNG, mặc định TẮT.
   Bật bằng `./run_robot.sh --slam-voxel --voxel-global --mapping`, `MECANUM_NAV_GLOBAL_VOXEL=1`,
   hoặc `ros2 launch mecanum_robot navigation.launch.py voxel_global:=true` (tự kéo `camera_3d:=true`).
   Node ADR-079 giờ phát thêm `/slam/voxel_projected_cloud` (PointCloud2 `base_link`, tâm voxel
   có z theo bin 0.05 m, tầm ≤ 2 m, cap 2000 điểm). `nav2_camera_3d.add_global_voxel_layer()`
   chèn `voxel_layer` giữa `static_layer` và `inflation_layer`, `combination_method=1`,
   `mark_threshold=2`, `publish_voxel_map:false`; **không** đọc `/camera/points_3d` raw ở global
   (ADR-048 vẫn cấm), không sửa `nav2_params.yaml` trên đĩa. Voxel grid 3D dùng chung
   `origin_z=0`, `z_resolution=0.05`, `z_voxels=12` với plugin; chiếu 2D = cột có voxel xác nhận,
   không dilation — inflation chỉ do `InflationLayer`. Flag/checkbox thiếu ⇒ global costmap y hệt
   hiện trạng; không autoload map, không restart Nav2, không goal/`cmd_vel`. Runtime RViz/costmap
   và khả năng planner không bị vỡ path vẫn **NOT VERIFIED** chờ user đo vật thật.
 - Khi lưu SLAM, dashboard giữ map gốc `<name>.yaml|.pgm` và tự tạo
  `<name>_normalized.yaml|.pgm`. Map normalized giữ origin/phạm vi vật lý, bảo toàn ô
  unknown, tăng độ phân giải tối đa 4 lần và được tự chọn cho AMCL/Nav2. Map gốc không
  bị ghi đè. App preview và RViz/map_server cùng dùng YAML được chọn; Nav2 costmap và
  route được vẽ chồng riêng trên occupancy map. Sao lưu map gốc, map normalized và
  graph GeoJSON cùng nhau.
- **SLAM/AMCL/Nav2:** tham số chung ở `src/mecanum_robot/config/nav2_params.yaml`,
  SLAM ở `slam_toolbox.yaml`; cấu hình phần cứng/laptop ở `robot.yaml`, EKF ở
  `ekf.yaml`, tay cầm ở `gamepad.yaml`.
- **Costmap:** global costmap dùng map tĩnh + LiDAR obstacle + inflation; local
  costmap dùng cửa sổ trượt + LiDAR obstacle + inflation. Hiện footprint là
  0.40 × 0.30 m; inflation radius là 0.16 m; cả hai là cấu hình
  collision/planning, không chỉ màu hiển thị.
- **Planner/controller:** SmacPlanner2D cho global path; Rotation Shim quay về
  hướng đoạn đầu của path khi lệch nhiều, rồi DWB lấy mẫu holonomic `vx/vy/wz` và
  dùng `ObstacleFootprint` critic để kiểm tra footprint. `min_vel_x: 0` ngăn
  path-following chủ động lùi; lùi ngắn vẫn có thể xảy ra trong recovery `BackUp`.
- **Giới hạn lệnh Nav2:** `laptop_controller.py` chỉ nhận `/cmd_vel_safe` khi ở
  mode NAV, kiểm tra freshness của encoder ESP32 và `/scan/local`, rồi đổi vận tốc
  mecanum sang RPM bốn bánh. Slider PWM Nav2 giới hạn 100–200 (ADR-039: 100 ≈ 30 rpm, 200 ≈ 60 rpm; thanh tự do cùng thang cho tay cầm/AI/AUTO/MIT, sàn 100 mọi chế độ), cập nhật SpeedLimit
  cho DWB/tốc độ quay Shim, và gửi PWM ceiling xuống STM32 để giới hạn đầu ra sau PID.
  Giá trị slider là trần công suất/tốc độ tối đa tương đương mức PWM điều khiển tay
  cầm; nó không buộc mỗi lệnh vận tốc nhỏ của DWB phải phát đúng PWM đó. Collision
  Monitor vẫn có thể giảm lệnh hoặc dừng robot để tránh vật cản. Firmware STM32 áp
  wheel trim theo tỷ lệ ở PWM thấp và chặn trim làm đảo chiều so với RPM mục tiêu;
  trước đây trim âm đã lưu (có giá trị tới -84) có thể triệt tiêu lệnh Nav2 nhỏ.
- **Smoother:** Nav2 `SimpleSmoother` được gọi trong BT custom cho NavigateToPose
  và NavigateThroughPoses; `velocity_smoother` làm mượt lệnh vận tốc riêng.
- **Recovery:** custom BT thử clear costmap, lùi ngắn, xoay có kiểm tra va chạm,
  chờ và giới hạn số lần; thông số UI lưu ở `robot.yaml` mục
  `mecanum_recovery`, cần khởi động lại Nav2 để nạp.
- **Costmap visualization:** nút dashboard chỉ bật/ẩn cloud RViz. Lệnh đi qua
  `/robot/rviz_costmap_visibility`; controller phát lại trạng thái ở
  `/robot/rviz_costmap_visibility/status`. Nếu đổi profile/frame, RViz có thể
  restart nhưng cloud gần nhất được giữ bằng transient-local QoS. Palette costmap
  RViz/dashboard/Costmap Studio dùng `mecanum_robot/costmap_palette.py` (ADR-091):
  xanh tím, xanh dương, cyan/turquoise và tím magenta trên dải 0..255. SAS Pre-Nav
  browser preview dùng bảng riêng đã chốt tại
  [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](SAS_COSTMAP_PREVIEW_SPEC.md); hai bảng
  màu cố ý tách riêng, không copy lẫn nhau. Rainbow của lớp LiDAR là intensity
  scan riêng, không phải costmap.

## Xung đột đã rà soát và giới hạn còn lại

### ESP32 offline dù cổng serial mở (kiểm tra 2026-10-30)

- Log gateway Pi vừa kiểm tra cho thấy `/dev/robot_esp32` mở ở 921600 baud nhưng
  nhiều lần báo không nhận telemetry JSON hợp lệ; `esp32_connected` được định nghĩa
  theo telemetry mới, không theo việc mở được USB-UART.
- Firmware source `ESP32_IO_BRIDGE_V4` dùng `Serial.begin(921600)` và chờ 600 ms
  trong `setup()`. Log ghi gateway gửi cấu hình chỉ vài mili giây sau khi mở serial,
  nên có race khởi động: lệnh cấu hình/`GETCFG` đầu tiên có thể bị firmware bỏ qua.
- `hardware_bridge.py` đã được sửa để chờ 750 ms sau mỗi lần mở cổng trước khi gửi
  cấu hình hoặc dò `GETCFG`. Thay đổi này mới nằm trong workspace; Pi đang dùng image
  đã build sẵn, vì vậy cần build/deploy image mới mới có hiệu lực trên robot.
- Tại thời điểm xử lý, SSH tới Pi `192.168.137.67:22` timeout, nên chưa xác minh
  được baud firmware thực tế và chưa triển khai/restart gateway. Nếu sau deploy vẫn
  không có telemetry, cần kiểm tra UART RX/TX, nguồn và baud firmware đang nạp trước
  khi thay đổi hoặc flash firmware. Không kết luận board hỏng chỉ từ `port_open`.
- Tunnel laptop hiện không thực sự lên: `pi-tunnel.service` đang lặp bootstrap,
  nhưng `tun0` không tồn tại và Windows không kết nối được tới Pi port 22. Windows
  đang có Wi-Fi `192.168.1.105`; adapter hotspot `192.168.137.x` không có địa chỉ
  IPv4 hoạt động. Cần khôi phục Mobile Hotspot/địa chỉ Pi trước khi dashboard có thể
  nhận lại telemetry hoặc triển khai image mới. Không restart gateway từ xa khi link
  này chưa hồi phục.

### Đã có khóa/định tuyến trong mã

1. Dashboard dừng SLAM trước khi bật AMCL và dừng localization khi quay lại SLAM;
   lý do là hai node đều phát `map→odom`.
2. STOP/MANUAL/MIT/AUTO/NAV/NL được phân quyền tại `laptop_controller`: Nav2 chỉ
   nhận `/cmd_vel_safe` trong NAV; dashboard/tay cầm chỉ nhận `/cmd_vel_teleop`
   trong MANUAL; MIT App Inventor chỉ nhận `/cmd_vel_mit` trong MIT; trợ lý AI chỉ
   nhận `/cmd_vel_nl` trong NL (cùng cổng an toàn MANUAL, ADR-030); AUTO chạy
   thuật toán nội bộ. Chọn mode mới gửi STOP trước khi cấp quyền mới. Các lệnh
   PWM4/WHEELRPM chỉ chạy ở MANUAL; PIDEN chỉ ở STOP/MANUAL. Đây là cổng lệnh
   vận tốc của controller, không chặn người cố ý phát lệnh thẳng xuống topic TX
   phần cứng.
   SLAM/AMCL là mapping/localization và không sở hữu quyền chuyển động: hai tác
   vụ khởi động ở STOP; người vận hành chọn MANUAL để lái tay hoặc điều khiển khi
   lập bản đồ. Khi bật Nav2 từ dashboard hoặc thấy goal Nav2 hoạt động trên ROS
   (kể cả Nav2 khởi chạy ngoài dashboard), dashboard chuyển sang NAV và tắt gamepad;
   khi dừng Nav2 hệ thống về STOP, cần chọn MANUAL lại để lái tay.
3. `app.py` dọn launch tree/node mồ côi thuộc dự án khi khởi động để tránh hai
   controller, EKF hoặc IMU filter cùng phát dữ liệu.
4. Nav2 dùng `/scan/local` theo đồng hồ laptop, không lấy scan Pi gốc có timestamp
   khác miền thời gian.
5. Hiển thị costmap tách khỏi costmap thực dùng cho planner/controller.

### Rủi ro khi vận hành

- Không khởi chạy thêm `core.launch.py`, `state_estimation.launch.py`, AMCL/SLAM,
  `robot_controller` hoặc RViz manager bằng terminal khi `app.py` đã quản lý cùng
  chức năng. Những tiến trình chạy tay ngoài launch tree có thể tạo publisher trùng.
- Một ROS node/phần mềm khác publish thẳng `/robot/bridge/stm32/tx` có thể bỏ qua
  arbitration của controller; không chạy bridge điều khiển thứ hai. Các nguồn
  MANUAL (phím, dashboard và tay cầm) cùng dùng một mode; chỉ sử dụng một nguồn
  MANUAL chủ động tại một thời điểm.
- Dữ liệu laser/TF không đồng bộ vẫn làm Nav2 đứng hoặc abort dù cấu hình khởi động
  thành công. Khi thấy extrapolation/stale observation, kiểm tra `/scan/local`,
  `/odom`, `map→odom`, AMCL pose và tốc độ vòng Nav2 trước khi nới tolerance.
- 0.16 m inflation radius không đảm bảo an toàn một mình: footprint thực phải đúng,
  LiDAR phải nhìn được vật cản và scan phải mới. Không xem đường màu RViz là cảm biến
  an toàn hay đem robot chạy sát tường chỉ vì costmap hẹp.
- **Costmap (đã sửa 2026-11-01):** local/global inflation radius và dashboard đều
  đặt tối thiểu `0.16 m`, vượt inscribed radius tính từ footprint `0.40 × 0.30 m`;
  xóa cảnh báo Nav2 cũ về inflation nhỏ hơn footprint. Đây là vùng đệm của planner,
  không thay cho footprint collision check hay thử nghiệm khoảng cách thực.
- Topic particle cloud có lớp RViz nhưng nếu AMCL không có scan/pose/TF hợp lệ thì
  lớp sẽ trống. Kiểm tra publisher `/particle_cloud`, `/amcl_pose`, `/scan/local`.
- Tài liệu lịch sử có số đo robot treo, cấu hình firmware và địa chỉ mạng cũ. Luôn
  lấy source/config hiện tại làm chuẩn; xác minh firmware trên thiết bị qua telemetry.

### Các mâu thuẫn tài liệu đã tìm thấy

- README trước đây ghi MPU6050, 50 Hz và `app2.py/app3.py`; code hiện chọn ICM-20948,
  `publish_rate_hz: 25` và workspace chỉ có `app.py` ở root.
- README/protocol cũ mô tả tay cầm phát `/cmd_vel`; code hiện phát
  `/cmd_vel_teleop` để tránh tranh lệnh Nav2.
- Báo cáo ngày 2026-10-20 ghi scan 10 Hz và các vị trí/chi tiết IMU cũ; `robot.yaml`
  hiện throttle scan là 7 Hz và cảm biến là ICM-20948. Các báo cáo đó là nhật ký đo,
  không phải tham số live.
- `docs/hardware/CHECKPOINT_esp32_fix.md` ghi trạng thái baud/đường serial tháng 10-19; hiện
  `robot.yaml` đặt `esp32_baud: 921600`. Không flash lại chỉ dựa trên checkpoint.

## Kiểm tra chuyển động và ESP32 — 2026-10-30

- Mã nguồn hiện đã cấu hình luồng Nav2: `/cmd_vel_safe` → kiểm tra mode NAV và
  freshness → giới hạn vận tốc/PWM → inverse kinematics mecanum → lệnh RPM cho
  STM32. SmacPlanner2D + Rotation Shim + DWB cho lập đường, xoay/di chuyển ngang
  và bám đường; giới hạn `min_vel_x: 0` tránh lùi dọc tuyến. Recovery `BackUp` vẫn
  được phép lùi ngắn.
- Log người dùng gửi trước đó có các lần `Goal succeeded` và log controller nhận
  lệnh RPM khác 0. Đây là bằng chứng Nav2 từng hoàn tất goal, không phải xác nhận
  chuyển động hiện tại sau mọi thay đổi.
- Lần kiểm tra gateway gần nhất: ESP32 firmware `IO_BRIDGE_V4_RT` phát
  `/robot/bridge/esp32/rx` ổn định khoảng 20 Hz. Gói lúc đọc báo `safety_stop=1`,
  `mode=0` (dừng an toàn/idle). Chưa phát lệnh chạy bánh trong lần kiểm tra này;
  do đó chưa xác nhận được chuyển động vật lý, tiếng động cơ hay khả năng quay đầu
  tại chỗ trên robot.
- Kết luận vận hành: logic điều hướng đã được cấu hình và có log goal thành công,
  nhưng chưa thể đánh dấu kiểm chứng end-to-end hiện tại là hoàn tất nếu chưa quan
  sát `/cmd_vel_safe`, RPM encoder, pose `/odom` và chuyển động thực trong một lần
  chạy có giám sát. Khởi động lại `app.py` để dashboard nạp cập nhật ESP32 mới.

## Phục hồi workspace

### Từ source archive

1. Giải nén source về `~/DoAn_XeTuHanh_ROS2`.
2. Khôi phục `~/maps/` và `~/.config/mecanum_robot/` từ archive user-data.
3. Cài Ubuntu/ROS dependencies và build lại:

```bash
cd ~/DoAn_XeTuHanh_ROS2
./scripts/install_dependencies.sh
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mecanum_robot
source install/setup.bash
```

4. Kiểm tra YAML, map YAML trỏ tới file PGM tồn tại, `robot.yaml` ports/baud, và
   profile DDS/tunnel trước khi mở app.
5. Khởi động `python3 app.py`. Không chạy thêm một stack core song song.

### Phục hồi Raspberry Pi

Pi cần Docker, GPIO UART/I2C, udev aliases, quyền thiết bị và dịch vụ tunnel/DDs.
Các script nguồn là `pi/setup_pi_host.sh`, `scripts/deploy_to_pi.sh` và
`tools/systemd/`. Sau khi khôi phục WSL/Pi, làm theo `tools/TUNNEL.md`, sau đó
`./scripts/deploy_to_pi.sh` và kiểm tra container `mecanum_hardware_gateway`.

`deploy_to_pi.sh` dùng `rsync --delete` cho workspace Pi và không đồng bộ user map
hay `~/.config/mecanum_robot`; tạo backup trước khi deploy, kiểm tra chính xác
`MECANUM_PI_HOST` và `MECANUM_PI_WORKSPACE`, không dùng Pi làm bản sao lưu duy nhất.
Triển khai source Pi có build Docker image, không tự flash ESP32/STM32.

### Kiểm tra sau khôi phục

- Pi: gateway/container đang chạy; `/dev/robot_esp32`, `/dev/serial0`, `/dev/i2c-1`,
  LiDAR và firmware đúng được nhận.
- Laptop: chỉ một `robot_controller`, một EKF, một IMU filter và một nguồn
  `map→odom`; topic `/scan/local` có dữ liệu mới.
- AMCL: map đúng, đặt 2D Pose Estimate, `/amcl_pose` và `/particle_cloud` xuất hiện.
- Nav2: global/local costmap nhận scan, pose nằm trên free cell, `/plan` có dữ liệu,
  `/cmd_vel` đi qua velocity smoother và robot ở mode NAV.
- Sao lưu thử: liệt kê archive và giải nén vào thư mục tạm; không chỉ kiểm tra file
  archive có tồn tại.

## Palette costmap tham chiếu — 2026-10-30

- Đã thay dải đỏ/vàng/xanh lá bằng palette xanh tím → xanh dương → cyan/turquoise
  → tím magenta theo ảnh tham chiếu. RViz cloud và dashboard dùng chung hàm màu;
  Nav2 OccupancyGrid cost 0..100 được scale lên dải 0..255.
- Hạ alpha của cả hai cloud costmap RViz từ 0.85 xuống 0.76 để nền map dễ nhìn hơn
  khi costmap global và local chồng lên nhau.
- Màu rainbow quanh robot là lớp scan LiDAR, giữ riêng theo cường độ phản hồi.
- Chưa có ảnh xác nhận sau thay đổi. Cần build package rồi khởi động lại `app.py`
  và RViz để nạp palette, sau đó đánh giá cả lớp global/local costmap và scan.

## Sự cố gateway phần cứng — 2026-10-30 (14:xx, ICT)

- Laptop vẫn khởi động dashboard/controller/IMU filter; Madgwick liên tục chờ
  `/imu/data_raw`. Trên Pi, container `mecanum_hardware_gateway` và các process
  `hardware_bridge`, `icm20948`, `sllidar_node`, `scan_throttle` vẫn đang chạy.
- Thiết bị Pi được nhận đúng alias: `/dev/robot_esp32` là CP2102 USB-UART,
  `/dev/robot_lidar` là CP2102N, `/dev/serial0` là UART GPIO cho STM32; I2C-1
  tồn tại. Gateway đã mở ESP32 ở 921600 baud và STM32 ở 115200 baud. ICM-20948
  trước đó trả WHO_AM_I `0xEA` và hiệu chuẩn gyro hoàn tất.
- Log Pi xác nhận ESP32 không gửi telemetry JSON hợp lệ dù bridge đã gửi `GETCFG`;
  LiDAR được nhận dạng/health OK nhưng `/scan_full` không nhận scan. Đây không
  phải lỗi cấu hình Nav2. Mở được cổng serial chỉ xác nhận USB-UART, không xác
  nhận ESP32 đang chạy firmware hoặc phát dữ liệu.
- Lúc kiểm tra, ROS CLI bên Pi không nhìn thấy publisher của `/imu/data_raw`,
  `/robot/bridge/esp32/rx` hay `/scan_full`; vì vậy dữ liệu cảm biến không đến
  được laptop. Pi và laptop cùng cấu hình domain 17, Discovery Server
  `10.200.0.1:11812`; hai đầu `tun0` đang UP (`10.200.0.1`/`10.200.0.2`).
  Laptop subscribe thử `/robot/hardware/status` cũng không nhận được publisher.
  Chưa có cơ sở để đổi baud hoặc kết luận firmware hỏng chỉ từ lỗi DDS.
- Lỗi trong luồng khởi động đã được sửa: trước đây `app.py` chỉ kiểm tra container,
  biến môi trường và file Fast DDS, rồi giữ gateway đang chạy mà không kiểm tra
  status thực tế qua tunnel. Nay app subscribe trực tiếp (bỏ qua ROS CLI daemon)
  vào `/robot/hardware/status`; nếu không nhận được status, app làm mới gateway
  tối đa một lần và xác nhận lại trước khi mở stack laptop. Status được publish
  kể cả khi cảm biến rời kết nối, nên phép thử tập trung vào DDS thay vì tình trạng
  sensor. Thay đổi nằm trong `src/mecanum_robot/mecanum_robot/app.py`; package đã
  build thành công. Chưa xác nhận runtime sau bản sửa. Làm mới gateway sẽ làm
  ICM-20948 gián đoạn ngắn; thao tác chỉ diễn ra khi status ROS không tới.
- STM32 bridge đã mở `/dev/serial0` và gửi `STOP`, `PIDEN,0`, `WATCHDOG,1,300`,
  `TEL,500`. Đây là trạng thái an toàn, động cơ phải đứng yên; PID chỉ được bật
  sau khi có lệnh cấu hình hợp lệ. Log đã thu thập chưa xác nhận rõ firmware STM32
  hoặc frame telemetry hiện tại, nên chưa kết luận board hỏng.
- Không restart container, mở lại cổng serial từ tiến trình khác, flash firmware,
  hoặc gửi lệnh chuyển động trong sự cố này. Các thao tác tiếp theo cần kiểm tra
  độc lập nguồn/đèn báo ESP32, STM32 và LiDAR; sau đó xác nhận publisher ROS bằng
  `ros2 topic info --verbose` và tần số bằng `ros2 topic hz` trên Pi/laptop. Nếu
  ESP32 vẫn không phát, kiểm tra firmware `IO_BRIDGE_V4_RT`, dây TX/RX/USB, nguồn
  và baud 921600; STM32 cần firmware `GATEWAY_V3_RT` và UART 115200.

## DDS và telemetry gateway — 2026-10-31

- Entrypoint `app.py` in rõ domain 17, Discovery Server `10.200.0.1:11812` và
  profile `tools/fastdds/laptop.xml`. Kiểm tra `/proc` của dashboard/controller
  đang chạy xác nhận ba biến `ROS_DOMAIN_ID=17`, `ROS_LOCALHOST_ONLY=0`,
  `ROS_DISCOVERY_SERVER=10.200.0.1:11812` cùng profile laptop đã được kế thừa.
  Vì vậy nhận định trước đây rằng nguyên nhân đã xác nhận là thiếu `export` là
  chưa đúng; không được xem thay đổi export là đã sửa xong lỗi DDS.
- Pi đang chạy container `mecanum_hardware_gateway` hơn 13 giờ, với domain 17,
  cùng Discovery Server và `/fastdds/pi.xml`. Tunnel `tun0` hai đầu còn địa chỉ
  `10.200.0.1`/`10.200.0.2`, Pi ping được server. Laptop đang có node dashboard,
  controller và IMU filter nhưng không nhận publisher Pi trên
  `/robot/hardware/status`, `/robot/bridge/{esp32,stm32}/rx`, hoặc `/imu/data_raw`.
  Đây là lỗi đường DDS/endpoint từ gateway tới laptop cần khoanh vùng riêng;
  các biến môi trường hiện tại đã khớp nhưng chưa chứng minh DDS hoạt động.
- Log khởi động gateway xác nhận node `hardware_bridge`, `icm20948`,
  `sllidar_node`, `scan_throttle` được chạy. ICM-20948 trả `WHO_AM_I=0xEA` và
  hoàn tất hiệu chuẩn gyro. Do đó IMU đã kết nối phần cứng ở phía Pi; cảnh báo
  Madgwick laptop chờ `/imu/data_raw` phù hợp với việc dữ liệu chưa tới laptop,
  không chứng minh cảm biến IMU hỏng.
- Gateway báo lặp rằng cổng serial ESP32 mở nhưng không nhận telemetry hợp lệ;
  log cũng báo `ESP32 telemetry, STM32` không có dữ liệu hợp lệ. Cả alias thiết
  bị USB/UART đều tồn tại, nhưng điều đó chỉ xác nhận thiết bị serial được gắn,
  không xác nhận firmware, baud, dây TX/RX hay board đang phát.
- LiDAR trả health `OK`, firmware 1.02 và chế độ scan 10 Hz khi khởi chạy, nhưng
  `scan_throttle` liên tục báo không có dữ liệu đầu vào `/scan_full`. Cần xử lý
  publisher/driver/luồng scan riêng; trạng thái health OK không có nghĩa scan
  ROS đang chạy.
- Trước khi người dùng yêu cầu reset, chưa restart gateway, reset MCU, mở serial
  từ tiến trình khác, gửi lệnh chạy bánh, hoặc flash firmware. Tại thời điểm đó,
  log cho thấy IMU nhận diện/calibrate được, còn ESP32 và STM32 không phát
  telemetry hợp lệ.

### Kết quả reset gateway theo yêu cầu — 2026-10-31

- Đã restart container `mecanum_hardware_gateway` trên Pi theo yêu cầu trực tiếp.
  Gateway khởi tạo các MCU ở trạng thái STOP và PID tắt; không phát lệnh làm quay
  bánh.
- Sau restart, laptop nhận `/robot/hardware/status` qua DDS. Status ghi
  `esp32_connected=true`, firmware `IO_BRIDGE_V4_RT`, ESP32 age 0,04 s,
  STM32 age 0,279 s, `stm32_error` và `esp32_error` rỗng. Laptop cũng nhận được
  mẫu `/imu/data_raw` và `/scan`; LiDAR `/scan_full` đã vào `scan_throttle` với
  720 mẫu và `/scan` đang có dữ liệu.
- Topic info trên laptop có subscriber cho `/robot/bridge/stm32/tx`, tức đường
  lệnh tới UART Pi đã hiện diện. Đây là xác nhận kết nối ROS/telemetry, không
  phải phép thử quay bánh.
- `safety_stop=true` ngay sau restart là trạng thái dừng mặc định khi ESP32 ở
  `STOP`/PWM bằng 0; không đồng nghĩa thiết bị offline. Không gửi lệnh chạy để
  bỏ trạng thái an toàn trong bước kiểm tra này.
- Reset đã khôi phục các luồng dữ liệu/endpoint đang thiếu. Chưa xác định được
  nguyên nhân sâu khiến gateway trước reset im telemetry; nếu lỗi tái diễn, cần
  so sánh tuổi status, serial RX và Discovery Server trước khi reset tiếp.
- Theo yêu cầu người dùng, đã gỡ MarkerArray chữ trạng thái phần cứng khỏi
  dashboard ROS bridge và khỏi cả hai cấu hình RViz. Trạng thái phần cứng vẫn
  được giữ trong dashboard. Display scan, costmap, đường đi và route không đổi;
  TF `imu_link` cũng được ẩn trong RViz để tránh thêm dấu hiển thị quanh robot.
  Cần mở lại `python3 app.py` để cấu hình mới xuất hiện trong cửa sổ RViz.

## Cập nhật độ bền telemetry — 2026-10-30

Log chạy thực tế cho thấy sau khi gateway được làm mới, LiDAR và IMU đã phát
dữ liệu; khoảng 34 phút sau laptop báo ESP32 encoder stale. Vì log gửi lên không
có trạng thái UART Pi được chụp đúng thời điểm đó, chưa thể kết luận board hay
tunnel vật lý là nguyên nhân. Cơ chế mới xử lý trường hợp DDS reader bị kẹt mà
không che lỗi mất cảm biến:

- Pi source mới phát `/robot/bridge/stm32/rx` và `/robot/hardware/status` bằng
  QoS `RELIABLE`, `KEEP_LAST(1)`; ESP32 encoder vốn đã dùng profile này.
- Log runtime sau đó cho thấy Pi đang chạy image cũ, phát STM32/status với
  `BEST_EFFORT`. Laptop subscriber và phép dò status dùng BEST_EFFORT để tương
  thích cả publisher cũ lẫn mới; đây là QoS tương thích rộng hơn.
- Laptop lưu thời điểm nhận status Pi. Nếu status Pi còn mới và Pi báo UART có
  telemetry mới, trong khi laptop không nhận ESP32/STM32 raw frame 2,5 giây,
  controller tạo lại subscriber liên quan tối đa mỗi 5 giây.
- Timeout encoder an toàn vẫn giữ nguyên: khi mất frame, odometry bằng 0 và IMU
  yaw được giữ; subscriber recovery không restart container, mở serial lần nữa,
  hoặc phát lệnh chuyển động.

Đây là tự phục hồi cho reader DDS bị treo tạm thời; nó không thể đảm bảo phần
cứng không bao giờ mất nguồn, cáp/UART không lỗi, hoặc tunnel không bị ngắt. Nếu
Pi cũng báo telemetry stale, cần xử lý phía thiết bị/serial; nếu Pi còn mới nhưng
laptop vẫn mất frame sau khi subscriber được tạo lại, kiểm tra Fast DDS Discovery
Server và tunnel. Thay đổi ở `qos.py`, `hardware_bridge.py`,
`laptop_controller.py`, `ros_bridge.py`, `app.py`; đã build package.

Sau khi mở lại app, log DDS chỉ rõ Pi đang chạy image cũ: hai publisher
`/robot/bridge/stm32/rx` và `/robot/hardware/status` **offering BEST_EFFORT**,
trong khi laptop reader mới **requesting RELIABLE**. ROS 2 không ghép các endpoint
này, nên STM32 hiện OFFLINE ở dashboard dù cổng/board có thể đang chạy. Đã sửa
laptop và dashboard dùng reader BEST_EFFORT (ghép được với cả publisher BEST_EFFORT
cũ lẫn RELIABLE mới), đồng thời trả app probe về BEST_EFFORT để không restart
gateway vô ích. Package đã build sau sửa. Cần khởi động lại app/controller để nạp
reader mới; Pi image không cần rebuild để xử lý lỗi QoS này.

Một nguyên nhân giật lag khi mapping bằng tay cầm đã được phát hiện trong mã:
Windows gửi khoảng 800 gói UDP/s, và bridge trước đây phát mọi gói thành `/joy`;
gamepad lại phát `/cmd_vel_teleop` trên từng mẫu. Mỗi callback khiến controller
đẩy lệnh bánh qua UART, vượt xa 50 Hz dự kiến. Đã đổi UDP bridge để chỉ cache
mẫu mới nhất và phát ở 50 Hz; gamepad cũng đọc mẫu mới nhất theo timer 50 Hz,
kể cả khi dùng tay cầm USB trực tiếp. Watchdog vẫn dừng robot nếu `/joy` quá hạn.
Package đã build thành công; cần khởi động lại các node gamepad/bridge để áp dụng.

### Kiểm tra đường điều khiển tay cầm và STM32 (2026-10-31)

- Telemetry trước đó cho thấy `/joy` có trục cần nhưng `buttons` không có L1;
  `/robot/gamepad/status` báo `deadman=false`, `state=deadman_released`. Gamepad
  cố ý phát lệnh 0 trong trạng thái này. Xem ánh xạ nút Windows bằng
  `py tools\\windows\\joy_win_sender.py --monitor`; giữ nguyên deadman safety.
- Gateway Pi phát `/robot/hardware/status` và laptop nhận được status khi ROS CLI
  chạy với `ROS_SUPER_CLIENT=TRUE`. Probe cũ trong `app.py` thiếu biến này nên
  Fast DDS Discovery Server không cung cấp topic/type discovery cho probe; app
  hiểu nhầm status là mất và thoát mã 5 dù tunnel, server và gateway đang hoạt động.
- Xác nhận sau khi bật super-client: laptop thấy một subscriber RELIABLE trên
  `/robot/bridge/stm32/tx` (Pi UART bridge). Vì vậy lỗi hiện tại là cấu hình probe
  của app, không phải thiếu subscriber bridge. STM32 trước đó vẫn báo `link_ok=0`;
  cần kiểm tra chuyển động sau khi app khởi chạy bình thường.
- Đã sửa `app.py` để đặt `ROS_SUPER_CLIENT=TRUE` cho cả probe status và probe
  subscriber; xác nhận thủ công trên laptop thấy status Pi và subscription STM32.
- Trong quá trình khoanh vùng, đã restart riêng tiến trình `hardware_bridge` một
  lần (PID đổi từ 23 sang 1252); container/IMU/LiDAR không bị restart. Việc này
  không phải nguyên nhân gốc; probe super-client mới là sửa lỗi dứt điểm mã thoát 5.
- Nếu app dừng với mã 5/6, sửa tunnel/Fast DDS/gateway trước khi chạy lại. Khi app
  mở được, xác nhận `deadman=true` và controller MANUAL; lệnh Nav2 cần mode NAV.
  Không gửi lệnh bánh cho robot đang đặt trên sàn khi chưa xác nhận telemetry.

### Sửa hồi quy khởi chạy gây reset phần cứng — 2026-10-31

- Nhật ký của lần chạy gần nhất cho thấy `/joy` đã nhận được L1, controller ở
  MANUAL và phát `Manual command accepted` với mục tiêu bánh khác 0 (ví dụ khoảng
  49,8 RPM). Đây chứng minh lệnh qua được gamepad và động học laptop; chưa chứng
  minh STM32 nhận lệnh hay bánh thực quay vì log không có telemetry target/measured
  RPM tương ứng.
- Tìm thấy hồi quy trong `app.py`: nếu ROS CLI probe không thấy status hoặc
  subscriber STM32, app tự restart gateway/`hardware_bridge` rồi thoát mã 5/6.
  Gateway restart làm ngắt/reset ESP32; bridge khởi tạo STM32 bằng `STOP` và
  `PIDEN,0`. Một lần probe DDS thiếu endpoint vì vậy đã có tác động lên phần cứng
  và chặn dashboard/controller khỏi mở, dù endpoint discovery có thể chỉ bị trễ.
- Đã sửa: probe status/subscriber hiện chỉ phát cảnh báo. App không tự restart
  gateway hoặc hardware bridge vì probe không thấy dữ liệu, và vẫn mở dashboard /
  controller để quan sát trạng thái. Nếu đường DDS thực sự đứt, lệnh không tới Pi;
  STM32 watchdog vẫn là lớp dừng độc lập. Cần xác minh `target_rpm` và `rpm` trong
  telemetry STM32 khi app được mở lại để phân biệt lệnh không qua UART với lỗi
  nguồn/driver/motor.
- Cập nhật `README.md` theo hành vi startup mới. Build
  `colcon build --symlink-install --packages-select mecanum_robot` thành công;
  không thử motor vì app và ROS phần cứng đang tắt.

### Sửa đường tay cầm Windows → động cơ (2026-10-31)

- Điều tra mã cho thấy cầu UDP mặc định giả định L1 vật lý của Windows luôn là
  WinMM bit 4. WinMM/DirectInput không chuẩn hóa thứ tự nút giữa các driver. Nếu
  stick có dữ liệu nhưng nút L1 không nằm ở bit 4, `/joy` vẫn fresh nhưng
  `gamepad_driver` báo `deadman_released` và cố ý phát lệnh 0; vì vậy việc app báo
  tay cầm đã kết nối chưa chứng minh nó cho phép chuyển động.
- `joy_udp_bridge` có tham số `windows_l1_bit` (0–13), ánh xạ bit được chọn sang
  Linux button 4, đồng thời không cho bit deadman đó kích hoạt thêm nút khác.
  Dashboard có ô **Bit WinMM của L1** và nút **Áp dụng ánh xạ L1**. Khi nhấn nút,
  chỉ cầu UDP được khởi động lại; driver tay cầm Windows tiếp tục chạy.
- Log cầu UDP hiển thị bit WinMM đang nhấn, bit L1 cấu hình và `L1 nhận=có/không`.
  Chọn bit xuất hiện khi nhấn riêng L1. Không bỏ khóa deadman.
- `/robot/gamepad/status` giờ báo các nút Linux nhận được và chỉ số deadman.
  Dashboard phân biệt tay cầm đang nhận dữ liệu nhưng deadman chưa nhận với deadman
  đã nhận nhưng cần đang giữa.
- `robot_controller` ghi log giới hạn tần số cho lệnh MANUAL bị từ chối vì mode khác
  MANUAL hoặc lệnh MANUAL đã nhận kèm `vx/vy/wz`, RPM mục tiêu FL/FR/RL/RR và trạng
  thái PID. Telemetry dashboard cảnh báo khi mode dashboard/controller không khớp
  hoặc controller chưa có RPM mục tiêu khác 0.
- Package `mecanum_robot` đã build thành công sau thay đổi. `app.py` hiện đã tắt nên
  chưa có xác nhận runtime hoặc quay bánh cho những thay đổi này. Khởi chạy lại app,
  kiểm tra lần lượt `L1 nhận=có`,
  `MODE=MANUAL`, log `Manual command accepted` và STM32 `target_rpm`/`rpm` khác 0.

Kiểm tra arbitration: nút bật SLAM chuyển controller về `STOP`, dừng Nav2 và
AMCL rồi chạy `slam_toolbox`; SLAM chỉ định vị/cập nhật bản đồ, không phát
`cmd_vel`. Chọn MANUAL mới bật tay cầm. Controller chỉ nhận `/cmd_vel_teleop` ở
MANUAL và `/cmd_vel_safe` ở NAV; chuyển sang MANUAL sẽ dừng Nav2. Vì vậy hai
thuật toán không cùng điều khiển bánh trong luồng dashboard chuẩn.

## Danh mục tài liệu

## Bài thử 8 hướng động cơ Mecanum (2026-10-31)

- Phân tích lần thử trực tiếp trước đó: STM32 telemetry có `link_ok=0`, `pwm`
  vẫn bằng 0; firmware watchdog/interlock vì vậy đã chặn output. Không thể kết
  luận H-bridge hoặc motor hỏng chỉ từ lần thử đó.
- Tool cũ phát `PWM4` một lần rồi chờ 10 giây; watchdog STM32 là 300 ms. Nhánh
  twist đồng thời dùng `/cmd_vel` dù controller chỉ nhận teleop trên
  `/cmd_vel_teleop` trong MANUAL.
- Đã cập nhật `calibrate_encoders.py`: PWM4 được làm mới 10 Hz qua controller,
  giữ MOTION_HINT lúc chuyển MANUAL và đọc telemetry STM32/ESP32/gateway,
  xác nhận kết nối và safety trước khi chạy,
  dừng khi mất link/interlock hoặc không thấy PWM thực tế. Dừng cuối gửi PWM 0
  lặp lại rồi gửi STOP.
- Cách chạy được ghi trong README. Chạy riêng `--phase 2 --pwm-mode`, 255 PWM,
  10 giây mỗi hướng và robot phải được kê bánh rời sàn. Cần tắt `app.py`, chạy
  một `state_estimation.launch.py` duy nhất làm controller/heartbeat.
- Đã chạy thử preflight thực tế với đúng Discovery Server `10.200.0.1:11812`.
  Gateway, ESP32 `IO_BRIDGE_V4_RT` và STM32 `GATEWAY_V3_RT` đều online; tuy
  nhiên STM32 vẫn báo `safety_stop=1`, nên tool từ chối bắt đầu 8 hướng. Không
  có lệnh PWM khác 0 được phát. Sau đó đã dừng controller laptop; telemetry cuối
  vẫn xác nhận `mode=STOP`, PWM/target/RPM bốn bánh đều 0.
- Lý do safety hiện có: ESP32 báo `sensor_ok=[0,0,0,0]`; LiDAR có khoảng cách
  gần nhất khoảng 16 cm, nhỏ hơn ngưỡng dừng 18 cm của vùng bên phải. Cần làm
  cho siêu âm có số đo hợp lệ và dọn vùng gần LiDAR, sau đó xác nhận safety nhả
  trước khi thử quay bánh.

## Đồng bộ lại chế độ MANUAL (2026-10-31)

- Dashboard có thể còn hiển thị `MANUAL` sau khi controller hoặc MCU khởi động
  lại trong trạng thái `STOP`. Trước đây bấm lại MANUAL chỉ bật tay cầm rồi thoát
  sớm, không phát lại `MODE,MANUAL`; vì vậy lệnh joystick có thể tới controller
  nhưng phần cứng vẫn khóa ở STOP.
- Đã sửa nhánh chọn lại MANUAL để phát lại `MODE,MANUAL` tới ESP32 và STM32
  trước khi bật gamepad. Không thêm nút, trường cấu hình hoặc thành phần giao
  diện nào.
- Đây là sửa logic đồng bộ mode; chưa xác nhận bánh quay trong runtime. Sau khi
  chạy app, xác nhận log `Manual command accepted`, ESP32 mode MANUAL và STM32
  `safety_stop=0`, sau đó mới thử bánh với robot được kê an toàn.

## Gateway không khởi động khi thiếu LiDAR (2026-10-31)

- Log `ERROR: missing device /dev/robot_lidar` cho thấy `pi/run_gateway.sh`
  thoát trước `docker run`. Vì vậy `hardware_bridge` (ESP32/STM32) và driver
  ICM-20948 đều không được chạy; đây là lý do ba phần cứng có thể cùng hiện
  offline dù chỉ thiết bị LiDAR bị thiếu.
- Đã bỏ LiDAR khỏi danh sách thiết bị bắt buộc. Nếu `/dev/robot_lidar` có mặt,
  gateway bind thiết bị và bật LiDAR; nếu thiếu, gateway cảnh báo và khởi chạy
  với `lidar:=false`. ESP32, `/dev/serial0` và `/dev/i2c-1` vẫn bắt buộc.
- Đã cập nhật README. Thay đổi script Pi cần được triển khai lên Pi trước khi
  lần chạy tiếp theo; lượt này không restart gateway hay phần cứng. Khi LiDAR
  vắng mặt, SLAM/Nav2 sẽ chưa có `/scan` cho tới khi sensor được kết nối lại.

- `README.md`: hướng dẫn người dùng và cách chạy.
- `docs/PROTOCOL.md`, `firmware/README.md`: wire protocol và firmware.
- `tools/TUNNEL.md`: WSL/Pi tunnel, Fast DDS Discovery Server và cài lại services.
- `docs/hardware/CHECKPOINT_esp32_fix.md`, `docs/COORDINATION.md`, và các file có ngày trong tên ở
  `src/mecanum_robot/`: hồ sơ lịch sử/đo đạc; đọc cùng cảnh báo ngày tháng, không
  thay cấu hình đang có.

## Kiểm tra cảm biến và thử 8 hướng trực tiếp (2026-11-01)

- Robot được người vận hành kê chắc, cả bốn bánh rời sàn. App ban đầu nhận
  `/robot/hardware/status` và subscriber STM32 qua Fast DDS. Telemetry xác nhận
  ESP32 `IO_BRIDGE_V4_RT`, STM32 `GATEWAY_V3_RT`, `link_ok=1`; lúc đầu cả hai ở
  `mode=STOP`, `safety_stop=1`.
- Đã đo subscriber ROS với QoS tương thích trong 5 giây: `/scan` 3.6 Hz,
  `/odom_raw` 15.6 Hz, `/odom` 15.0 Hz, `/imu/data_raw` 20.6 Hz,
  `/imu/data` 20.8 Hz. Các nguồn đều có dữ liệu; tốc độ `/scan` thấp hơn mục
  tiêu 10 Hz cần kiểm tra thêm. Controller liên tục cảnh báo TF `odom→laser`
  chưa kịp theo timestamp scan và phải thay/bỏ scan đang chờ; chưa nên xem chất
  lượng đồng bộ scan/odom là đạt.
- Đóng app để tránh dashboard ở STOP tranh quyền; khởi chạy duy nhất
  `state_estimation.launch.py`. Bài thử 8 hướng đã bắt đầu ở hướng tiến, PWM 255,
  nhưng feedback STM32 vẫn `pwm=[0,0,0,0]`, RPM đều 0 và encoder không đổi. Tool
  tự hủy phần còn lại sau hướng đầu và gửi PWM 0/STOP. Không có kết quả chuyển
  động để tính cân bằng bánh.
- Lệnh MODE/MANUAL không chuyển bánh làm STM32 báo `mode=1`, `safety_stop=0`.
  Một lần lệnh PWM được firmware nhận ở `control_kind=2`, nhưng feedback PWM vẫn
  bằng 0 trong bài thử. Vì vậy chưa thể kết luận lỗi nằm ở motor, L298N, wiring,
  firmware output hay đường command; cần kiểm tra thêm tín hiệu PWM tại chân
  STM32/L298N và nguồn driver trước khi hiệu chuẩn.
- Không thay đổi CPR, wheel PID hoặc trim. Đặc biệt giữ nguyên cấu hình trim đang
  lưu tại `~/.config/mecanum_robot/wheel_pid.json` cho tới khi có phép đo RPM/tốc
  độ bánh hợp lệ; không hiệu chuẩn từ các encoder đứng yên.
- Sau phép đo đã gửi STOP, đóng launch chẩn đoán và khôi phục `python3 app.py`.
  App xác nhận lại hardware status/subscriber STM32, Madgwick nhận IMU đầu tiên,
  controller nhận scan LiDAR đầu tiên. Không có thay đổi source code trong lượt
  này.

## Công cụ đo và cân trim 8 hướng (2026-11-01)

- Thêm `scripts/calibrate_mecanum_8_directions.py`: hai pha, mỗi pha chạy tám
  mẫu chuyển động FL/FR/RL/RR; pha kiểm tra PWM tối đa mặc định 255, pha đo cân
  tốc mặc định PWM 180 để tránh bão hòa trim. Thời lượng mặc định 10 giây/hướng,
  nghỉ 2 giây giữa hướng.
- Ghi RPM, PWM feedback, encoder delta từng hướng vào
  `/tmp/mecanum_8_direction_calibration.json`. Tính candidate trim theo RPM trung
  vị từng bánh, giới hạn thay đổi ±10 mỗi lượt. Mặc định chỉ tạo report; chỉ lưu
  `wheel_pid.json` nếu gọi rõ `--apply-trim` và cả 16 lượt đều qua kiểm tra link,
  interlock, output PWM và encoder. Sau khi lưu, cần khởi động lại controller để
  nạp trim mới; tool không áp dụng cấu hình mới vào controller đang chạy.
- Khi abort hoặc Ctrl+C, công cụ gửi PWM 0 và STOP rồi ghi report tình trạng.
  Cần tắt `app.py` và chỉ chạy một `state_estimation.launch.py` để tránh nguồn
  dashboard STOP tranh quyền. Chưa chạy công cụ mới trên robot trong lượt này;
  app đang được giữ chạy sau phiên kiểm tra trước. Hiệu chuẩn từ bánh nâng khỏi
  sàn chỉ là bước đầu, cần xác nhận quãng đường trên sàn ở tốc độ thấp.
- README đã bổ sung cách chạy, vị trí report và điều kiện áp dụng trim.
- Điều tra lần chạy ngày 2026-11-01: gateway cấu hình STM32 `TEL,500` (2 Hz),
  nhưng tool ban đầu chỉ chấp nhận telemetry mới hơn 0,45 giây và đòi tối thiểu
  20 mẫu độc lập trong 10 giây. Ngưỡng freshness ngắn hơn chu kỳ phát thực tế
  gây abort giả giữa hai frame. Đã sửa freshness thành 1,25 giây, chỉ đếm mỗi
  frame mới một lần và hạ yêu cầu mẫu độc lập xuống 12/10 giây. Lần chạy lỗi
  gửi STOP trong finally; đây là lý do trạng thái đọc sau đó là mode=STOP và
  safety_stop=1, không phải bằng chứng MCU offline. Không phát sinh dữ liệu hiệu
  chuẩn hay thay đổi trim. Kiểm tra cú pháp Python thành công.
- Theo yêu cầu chạy lại với 20 giây/hướng, bổ sung vào tool lượt `trim_verification`
  ở WHEELRPM kín vòng sau khi gửi candidate `TRIM` trực tiếp tới STM32. Khi gọi
  `--apply-trim`, file chỉ được ghi sau khi lượt xác minh đủ telemetry/RPM/encoder;
  thời lượng xác minh dùng cùng `--seconds`. README nêu rõ kết quả bánh treo đo
  tốc độ quay, không thay thế phép đo quãng đường thực trên sàn.
- Phiên chạy xác minh thực ngày 2026-11-01 vẫn chưa thể hiệu chuẩn: freshness
  1,25 giây đã loại bỏ lỗi stale giả, nhưng lượt PWM tối đa dừng ở hướng đầu vì
  STM32 không báo `control_kind=CONTROL_DIRECT`, PWM/RPM vẫn bằng 0. Snapshot cho
  thấy STM32/ESP32 online, `link_ok=1`, mode MANUAL, safety=0; laptop status cũng
  mode MANUAL, không lỗi protocol. Lệnh `PWM4,255,255,255,255` có xuất hiện trên
  `/robot/command`, nhưng chưa có xác nhận đầu ra STM32. Tool đã gửi STOP an toàn;
  không lưu/đổi trim (vẫn `[-83,-75,-69,-83]`). `app.py` được khởi động lại và
  xác nhận hardware status/subscriber STM32; cảnh báo còn 2 publisher `/imu/data`
  cần điều tra riêng. Không tuyên bố đã hoàn thành test/calibration.

## Hoàn tất đo và hiệu chuẩn 8 hướng (2026-11-01)

- Bánh xe được người dùng kê cao/rời sàn. Đã chạy đủ 8 hướng ở PWM 255 trong
  20 giây/hướng, nghỉ 5 giây; sau đó đo encoder ở PWM 180 cùng thời lượng để
  tính trim. Kết quả đầy đủ nằm tại
  `/tmp/mecanum_8_direction_calibration_2026-11-01.json`.
- Lượt kiểm chứng ban đầu cho thấy FL/RL bị bão hòa khoảng 70–78 RPM trong khi
  FR/RR chỉ khoảng 31–34 RPM. Đối chiếu luồng dữ liệu xác định lỗi dấu kép: ESP32
  đã áp dụng `ENCDIR=-1,1,-1,1`, trong khi laptop lại áp dụng
  `encoder_polarity=-1,1,-1,1`; laptop gửi tiếp dấu này về Pi bằng `ENCPOL4`, làm
  relay RPM cho STM32 đảo FL/RL lần thứ hai. Lỗi nằm ở quy ước dấu feedback kín vòng.
- Đã thống nhất một tầng chuẩn hóa: ESP32 giữ `ENCDIR=-1,1,-1,1`; laptop và relay
  RPM Pi dùng identity `[1,1,1,1]`. Cập nhật `robot.yaml`, mặc định controller,
  chú thích hardware bridge và bộ đo độc lập. Bộ đo đặt lại ENCPOL4 identity trước
  khi thử để sửa trạng thái còn lưu trong gateway mà không restart gateway.
- Chạy lại xác minh kín vòng ở 35 RPM đủ 8 hướng. Tốc độ trung bình từng bánh ở
  tiến: `[31.52,33.07,32.62,31.62] RPM` (độ rộng so với median 4.8%); lùi:
  `[31.84,33.47,32.99,31.60]` (5.8%); ngang trái (7.6%), ngang phải (5.3%).
  Các hướng chéo dùng đúng hai bánh: độ rộng 0.2–2.1%. Mỗi bánh đều có encoder
  thay đổi theo hướng lệnh, không còn hai bánh bão hòa do sai dấu.
- Candidate trim `[-84,-74,-66,-84]` đã qua đủ 8 hướng và được lưu tại
  `~/.config/mecanum_robot/wheel_pid.json` (PID mỗi bánh vẫn kp=0.7, ki=kd=0).
  Báo cáo kiểm chứng: `/tmp/mecanum_8_direction_verification_after_polarity_fix.json`.
  Công cụ kết thúc bằng PWM 0/STOP. App/controller chưa được khởi động lại trong
  lượt này; controller sẽ nạp trim khi chạy lại. Bánh treo xác nhận cân tốc độ,
  không chứng minh quãng đường trên mặt sàn bằng tuyệt đối; cần xác nhận thực địa
  ở PWM thấp trên bề mặt phẳng.
- `colcon build --symlink-install --packages-select mecanum_robot` hoàn tất sau
  thay đổi source. README đã đồng bộ cách test độc lập và quy ước dấu encoder.

## Sửa bánh không lệnh bị giật ở đường chéo (2026-11-01)

- Triệu chứng được báo khi test `PWM4` chéo: bánh không được cấp lệnh (đặc biệt
  RL/RR) thỉnh thoảng giật nhẹ. Firmware đã có phanh động cho bánh target 0 ở
  nhánh WHEELRPM, nhưng nhánh `CONTROL_DIRECT`/PWM4 gọi `setMotors()` không bật
  `brakeIdle`; bánh rời lệnh do đó thả trôi và con lăn Mecanum có thể back-drive
  nó theo nhịp khi các bánh chéo kéo khung.
- Đã sửa nhánh PWM4: bánh có PWM 0 được phanh động cả khi bánh khác chạy lẫn
  trong lệnh PWM4 toàn 0 giữa các hướng. Lệnh STOP/safety stop vẫn đưa ngõ ra về
  thả trôi.
- Đã build và nạp firmware qua ST-Link trên Pi; OpenOCD báo `Verified OK`, target
  3.24 V. Sao lưu flash trước khi sửa ở
  `/tmp/stm32_backup_2026-11-01_before_pwm4_brake.bin` và trước lần nạp cập nhật
  ở `/tmp/stm32_backup_2026-11-01_before_pwm4_brake_v2.bin`. Binary/HEX ở
  `/tmp/stm32_pwm4_brake_build/`.
- Bổ sung `scripts/verify_diagonal_idle_brake.py`; bài kiểm tra trực tiếp dùng
  PWM 115, mỗi hướng chéo 3 giây, nghỉ 2 giây. Sau bản nạp cuối, encoder của các
  bánh không được lệnh đều đứng yên trong cả bốn hướng: forward-left
  `[FL=0,RR=0]`, reverse-right `[FL=0,RR=0]`, forward-right `[FR=0,RL=0]`,
  reverse-left `[FR=0,RL=0]`. Hai bánh được lệnh có encoder counts khoảng
  2,188–2,535 mỗi lượt. Công cụ kết thúc bằng PWM 0/STOP.
- Trước khi phanh cả khoảng PWM4 zero, mẫu ngắn có tối đa 98 count ở bánh không
  lệnh lúc đổi hướng; sau khi cập nhật và nạp lần hai, cả bốn phép đo khi lệnh
  chéo đang hoạt động đều bằng 0. Kiểm tra cú pháp script thành công.

## Sửa hướng chéo tay cầm (2026-11-01)

- Phân tích `gamepad_mecanum_twist()` cho thấy cần trái mecanum 360° lọc deadzone
  riêng trên X và Y. Với joystick analog, phép biến đổi phi tuyến riêng từng trục
  làm thay đổi góc vector tùy độ lệch của cần; véc-tơ chéo có thể lệch mạnh về
  ngang hoặc tiến/lùi. Kênh trục phải và quyền điều khiển `/cmd_vel_teleop` không
  đổi.
- Thay bằng deadzone tròn theo độ lớn vector; giữ nguyên tỷ lệ X:Y, chỉ co giãn
  độ lớn sau deadzone, giới hạn đầu ra tại đường chéo ngoài cùng. Ánh xạ vẫn theo
  `vx` tiến/lùi, `vy` ngang và cùng scale 0.22 để giữ mẫu bánh chéo mecanum.
- Build ROS 2 hoàn tất; chưa đo chuyển động vật lý trong lượt này. Xác minh trên
  robot cần quan sát `/robot/gamepad/status` hoặc lệnh `vx/vy`, rồi thử chéo ở
  tốc độ thấp trước khi chạy nhanh.
- Rà soát AMCL/Nav2 tìm thấy inflation radius `0.10 m` thấp hơn inscribed radius
  của footprint, trùng cảnh báo trong log Nav2 trước đó. Đặt cả local/global và
  giới hạn dashboard thành `0.16 m`; YAML parse và build package hoàn tất.

## Khôi phục hiển thị map sau khi chỉnh map (2026-11-01)

- Log AMCL cho thấy map đã được nạp thành công: `map_server` đọc
  `/home/minhquan/maps/room_map_normalized.yaml` (612×416, 0.0125 m/cell), AMCL
  nhận OccupancyGrid và lifecycle manager báo cả `map_server` lẫn AMCL active.
  Vì vậy lỗi không nằm ở YAML/PGM hoặc bước AMCL đọc map.
- RViz của dự án tắt display OccupancyGrid gốc để tránh lỗi shader WSLg, và vẽ
  map qua `/map/visual_markers`. Controller chuyển `/map` thành MarkerArray với
  QoS transient-local để RViz vừa mở lại nhận snapshot.
- Tìm thấy đầu vào `/map` của controller lại dùng QoS volatile. Đã thêm
  `MAP_SNAPSHOT_QOS` reliable/transient-local/depth 1 và dùng cho subscription
  `/map`, để map_server gửi lại map tĩnh kể cả khi controller kết nối sau lần
  publish đầu tiên. Cặp QoS đầu ra marker và RViz đã là transient-local.
- Các dòng `SIGINT` xuất hiện trước cảnh báo heartbeat `map_server` và lỗi
  `RCLError` của lifecycle manager Nav2 cho thấy launch đang bị dừng cùng lúc;
  lỗi lifecycle manager là lỗi teardown/race trong lúc shutdown, không phải bằng
  chứng map server từ chối map. Collision Monitor lỗi theo khi Nav2 context đã
  đóng. Không sửa stack lifecycle chỉ dựa vào log shutdown này.
- Map mới được đọc sau lần thay đổi chưa thể xác nhận trực tiếp vì app/ROS không
  còn chạy trong môi trường kiểm tra. Cần build package rồi mở AMCL; xác nhận
  `/map` và `/map/visual_markers` đang phát, RViz Fixed Frame=`map`, và display
  `SLAM Map (occupancy)` bật. `room_map_normalized.pgm` hiện có quyền `0600` cho
  chủ sở hữu `minhquan`; map_server cùng user có thể đọc file.
- Rà lại lúc AMCL vẫn không thấy map: `rviz_mode_manager` chỉ ghi log Fixed Frame
  `map`, nhưng bản RViz tạm vẫn sao chép `Fixed Frame: odom` từ cấu hình SLAM.
  Đã sửa trình quản lý để ghi `map` thật vào `Visualization Manager.Global Options`
  ở chế độ AMCL/map tĩnh và trả về `odom` khi chạy SLAM.
- Log tiếp theo cho thấy RViz gửi initial pose ở thời điểm hiện tại, sớm hơn
  odometry mới nhất khoảng 44 ms; AMCL cảnh báo extrapolation tương lai ngay trước
  khi đặt pose. Đã sửa `ros_bridge.py` để dashboard gửi stamp zero và tự phát lại
  một bản zero-stamped cho pose do RViz gửi. AMCL sẽ dùng transform odom mới nhất;
  bản sao zero-stamped không bị relay lặp lại.
- Log Nav2 mới tiếp tục cho thấy TF request đi trước odom 8–100 ms ở controller và
  Collision Monitor; vòng điều khiển phát `wz=-0.129 rad/s`, tương đương khoảng
  7 RPM/bánh, thấp hơn vùng khởi động đáng tin cậy của motor. Đã tăng transform
  tolerance ở controller, DWB, local/global costmap và Collision Monitor lên
  0.5 s để cho phép chờ nhịp TF EKF kế tiếp.
- Đã đặt ngưỡng vận tốc DWB khởi tạo gần mức PWM sàn của motor (`min_speed_xy`
  0.09 m/s, `min_speed_theta` 0.43 rad/s), rồi cập nhật động theo PWM Nav2 và
  giới hạn vận tốc dashboard. Collision Monitor vẫn nhận `/cmd_vel` và phát
  `/cmd_vel_safe`; không nâng sàn lệnh sau safety filter. Controller giờ ghi cả
  lệnh trước/sau Collision Monitor để phân biệt DWB chọn quá chậm hay bộ lọc an
  toàn giảm tốc.
- Các dòng `inflation_radius=0.10 < inscribed radius=0.16` vẫn còn trong YAML hiện
  tại; đây là cảnh báo riêng về vùng inflation/footprint, không phải nguyên nhân
  trực tiếp của PWM nhỏ. Khi global costmap dùng map đã chuẩn hóa 0.0125 m/cell,
  0.10 m tương đương 8 ô (không phải 2); cần chọn giữa giới hạn 2 ô hiển thị và
  khuyến nghị inflation phủ footprint trước khi thay thông số này.
- Kiểm tra cú pháp Python và parse cả hai YAML thành công; `colcon build
  --symlink-install --packages-select mecanum_robot` hoàn tất thành công ngày
  2026-11-01. Build chỉ cập nhật phần mềm laptop; không nạp firmware STM32.

## Thu hẹp phần costmap nhìn thấy trong RViz (2026-11-01)

- Ảnh cho thấy cả cloud Global và Local Nav2 costmap đều bật, khiến snapshot
  toàn cục bị phủ thêm cloud local đang cập nhật theo LiDAR. Đã tắt display
  `Local Nav2 costmap` mặc định trong RViz; local obstacle/inflation costmap
  vẫn chạy bình thường cho DWB và Collision Monitor, chỉ không vẽ chồng lên map.
- Global và local inflation radius vẫn giữ `0.16 m`, mức tối thiểu hiện cấu hình
  an toàn cho footprint 0.40×0.30 m (inscribed radius xấp xỉ 0.15 m). Không hạ
  xuống dưới footprint vì sẽ làm giảm khoảng đệm chống va chạm.
- Tăng `cost_scaling_factor` mặc định lên `30.0` (giới hạn UI tối đa), để chi phí
  mềm suy giảm nhanh hơn ngoài vùng footprint; static layer và map lưu không đổi.
  Cập nhật cả YAML Nav2 và mặc định slider trong dashboard.
- Cần khởi động lại Nav2 để áp dụng inflation mới. Người dùng có thể bật lại
  display Local Nav2 costmap trong RViz khi cần chẩn đoán dữ liệu né vật cản.

### Cập nhật theo giới hạn hai ô

- Yêu cầu mới đặt bán kính inflation tối đa là 2 ô. Với local/global costmap
  resolution `0.05 m/cell`, đã đặt cả hai về `0.10 m`; slider cho chọn 1–2 ô
  (`0.05–0.10 m`) và không cho vượt quá hai ô.
- Static layer và bản đồ lưu giữ nguyên. DWB footprint critic và Collision
  Monitor vẫn xét footprint toàn robot; do inflation mềm nhỏ hơn footprint,
  global planner có thể chọn đường sát tường hơn, còn controller/collision
  monitor là lớp kiểm tra va chạm cuối.

## Ngưỡng khởi động Nav2 và phục hồi khi kẹt (2026-11-01)

- Log mới cho thấy DWB/Rotation Shim phát lệnh quay `0.15 rad/s` (xấp xỉ 8
  RPM/bánh), thấp hơn ngưỡng motor chạy ổn định; Collision Monitor đôi lúc còn
  giảm lệnh xuống `0.049–0.065 rad/s`. Tăng PWM ceiling đơn thuần không thể làm
  lệnh vận tốc thấp mạnh hơn.
- Đặt thanh PWM riêng Nav2 có đáy 120/255; các lệnh từ dashboard, controller và
  ROS bridge đều chặn giá trị dưới 120. Manual và các thanh PWM khác giữ nguyên
  dải 100–200. DWB speed floor được tính từ 120 PWM và thông số bánh đang khai
  báo; tăng giới hạn mẫu lên để vẫn còn khoảng vận tốc khả thi sau SpeedLimit.
- Lượt tune sau cho thấy quay nhanh 6.0 rad/s² làm khởi động gắt. Đã giảm giới
  hạn gia tốc quay Rotation Shim và recovery Spin xuống 2.5 rad/s² trong khi giữ
  vận tốc sàn 120-PWM-equivalent. Velocity smoother giới hạn gia tốc tịnh tiến
  0.50 m/s², quay 2.5 rad/s² và bật `scale_velocities` để giữ hướng chuyển động
  khi một trục bị giới hạn. Không nâng lệnh sau Collision Monitor.
- Bật EKF `predict_to_current_time` để dự đoán odometry tới thời điểm laptop hiện
  tại, xử lý độ trễ TF 50–190 ms thường thấy trong log; vẫn giữ nguyên các phép
  đo encoder và gyro làm đầu vào bộ lọc.
- RViz mapping đã bật sẵn `/plan` (đường toàn cục trước khi robot chạy); thêm
  `/local_plan` màu cam để thấy đường điều khiển cục bộ khi robot bám tuyến.
- Ổn định costmap Nav2: global costmap chỉ kết hợp map tĩnh + inflation; scan
  động được giữ trong local costmap và Collision Monitor để tránh chồng hai
  bản sao tường lệch thời gian lên global planner. Inflation đặt mức tối thiểu
  theo footprint (0,16 m), với cost scaling cao để dải mềm ngoài vùng thân giảm
  nhanh. Dashboard không cho lưu radius thấp hơn footprint và không còn giả định
  mỗi ô map luôn là 5 cm; map chuẩn hóa có thể dùng ô 1,25 cm.
- Cập nhật trang Nav2/Costmap và logic lưu/nạp của dashboard tương ứng; build
  `colcon build --symlink-install --packages-select mecanum_robot` thành công
  sau thay đổi ngày 2026-11-01. Cần restart app/Nav2 để nạp cấu hình mới.
- Bù dead-zone riêng cho WHEELRPM Nav2 trong STM32: khi target bánh khác 0,
  duty được ánh xạ từ sàn 120 PWM tới PWM cap do dashboard chọn; bánh target 0
  giữ nguyên 0. Slider vẫn là trần, không áp cùng PWM lên cả bốn bánh để không
  phá tỉ lệ mecanum. Log Nav2 nay kèm duty PWM thực từ telemetry STM32 nếu dữ
  liệu còn mới. Sketch `STMicroelectronics:stm32:GenF1` biên dịch thành công;
  package ROS cũng build thành công ngày 2026-11-01. Firmware chưa được nạp lên
  STM32; cần nạp sketch mới rồi khởi động lại app để thay đổi hoạt động trên xe.
- Bổ sung telemetry `nav_pwm_active`, `nav_pwm_limit`, `pwm_hz` và phiên bản nhận dạng
  `GATEWAY_V3_NAVPWM120_20K_ARMED` vào STM32; laptop sẽ báo lỗi rõ khi PWM thực thấp hơn
  120, cap chưa được nhận, hoặc firmware đang chạy chưa phải bản mới. Log người
  dùng ngày 2026-11-01 cho thấy PWM thực 16/-26/34/-16 dù cap=200, khẳng định
  STM32 thực tế chưa áp dụng bù dead-zone. Việc sửa source/biên dịch không tự
  cập nhật firmware trên STM32: phải nạp sketch mới qua ST-Link trước khi chạy
  Nav2 lại. Đây là nguyên nhân trực tiếp khiến động cơ rít nhưng không đủ lực.
- Sau đó thêm sàn vận tốc ở cổng `/cmd_vel_safe`: chỉ khi `/cmd_vel` và lệnh đã
  qua Collision Monitor tương đương nhau, lệnh Nav2 không-zero được scale đồng
  đều các trục tới mức tương ứng 120 PWM. Không nâng lệnh đã bị Collision Monitor
  giảm hoặc dừng. Log ghi `PWM-floor velocity applied` khi có scale này. Đây
  giữ bánh đang chạy khỏi lệnh RPM siêu nhỏ mà vẫn giữ nguyên hướng mecanum.
- Để robot tránh xa dải cost và bớt phản ứng với một scan nhiễu đơn lẻ, costmap
  local/global dùng inflation radius 0,32 m, cost scaling 6, DWB tăng trọng số
  BaseObstacle lên 0,12, Smac cost penalty 2,0; local obstacle source giữ scan
  0,25 giây. Dashboard mặc định/giới hạn lưu tương ứng đã cập nhật. Dải mềm có
  thể làm hẹp lối đi khả dụng; footprint vẫn là biên va chạm cứng và Collision
  Monitor vẫn có quyền giảm tốc/dừng.
- Xác nhận build ROS `colcon build --symlink-install --packages-select
  mecanum_robot` thành công; sketch STM32 `STMicroelectronics:stm32:GenF1`
  biên dịch thành công. Việc biên dịch không nạp firmware lên STM32. Không thể
  xác nhận động cơ đã hết rít hoặc xe đã chạy thật cho tới khi sketch mới được
  nạp và telemetry báo `GATEWAY_V3_NAVPWM120_20K_ARMED`, `nav_pwm_active=1`,
  `pwm_hz=20000`.
- Đặt PWM carrier của TIM2 trên PA0..PA3 từ mặc định nghe được sang 20 kHz để
  giảm tiếng rít tần số PWM; USART1/Serial1 vẫn chạy 115200 baud độc lập. L298
  datasheet của ST nêu commutation frequency typ. 25 kHz, max. 40 kHz tại 2 A;
  bản firmware dùng 20 kHz. Tiếng cơ khí/động cơ vẫn cần xác nhận trên phần cứng.
- Behavior Tree Nav2 đã có nhánh phục hồi: xóa costmap local/global, lùi ngắn,
  quay một phần vòng và chờ, rồi thử lại có giới hạn. Nếu đường thoát bị footprint
  chặn hoặc LiDAR còn thấy vật cản thật, robot phải dừng thay vì cưỡng ép đi qua.
- Các lỗi `transformPoseInTargetFrame` vẫn tái diễn dù tolerance đã tăng; log cho
  thấy TF mới nhất trễ 16–100 ms và controller bỏ lỡ 10 Hz. Vì thế không thể coi
  TF đã được khắc phục hoàn toàn chỉ bằng tăng tolerance. Cần đánh giá log sau
  khi khởi động lại với các thay đổi PWM/gia tốc; không được bỏ qua lỗi TF hoặc
  vô hiệu Collision Monitor.
- Kiểm tra YAML/RViz và build lại
  `colcon build --symlink-install --packages-select mecanum_robot`: thành công
  ngày 2026-11-01. Cần khởi động lại dashboard/Nav2 để áp dụng. Build không nạp
  firmware STM32 và chưa xác nhận chuyển động vật lý trên robot.

### Cập nhật nạp STM32 qua ST-Link (2026-11-01)

- Sau khi người dùng rút/cắm lại ST-Link, Pi nhận thiết bị `0483:3748`; OpenOCD
  đọc được STM32F103, SWD DPIDR `0x1ba01477`, target voltage 3.236874 V.
- Đã chuyển `/tmp/mecanum_stm32_navpwm/STM32_Mecanum_GATEWAY_V3.ino.bin` lên
  Pi và nạp tại `0x08000000`. OpenOCD kết thúc với `** Verified OK **` và
  `** Resetting Target **`; đây xác nhận flash bytes, không xác nhận động cơ chạy.
- Truy vấn chỉ đọc `/robot/hardware/status` và `/robot/bridge/stm32/rx` bên trong
  gateway không tìm thấy publisher/type qua DDS trong lượt này. Vì vậy chưa có
  xác nhận telemetry `GATEWAY_V3_NAVPWM120_20K_ARMED`, PWM thực, encoder hoặc âm thanh
  sau khi nạp; cần khởi động lại app/gateway bình thường rồi đọc telemetry trước
  khi đánh giá robot trên sàn.
- `README.md` đã đồng bộ trạng thái nạp và giới hạn xác nhận. Không chạy lệnh
  chuyển động tự động trong lần này.

### Khôi phục LaserScan/RViz và bind USB LiDAR (2026-11-01)

- Cấu hình RViz mapping đã bật `LiDAR scan (current)` trên `/scan/visual`; topic
  này do laptop controller phát sau khi nhận `/scan` và xác nhận TF `odom→laser`.
  Vì vậy RViz không có scan để vẽ khi Pi không phát `/scan_full`.
- Gateway ghi nhận LiDAR C1 trên `/dev/robot_lidar` (CP2102N, serial
  `f0bf...0014`), từng khởi động khỏe và báo 10 Hz. Sau sự kiện USB, kernel ghi
  `cp210x ... urb stopped: -32`; Pi `scan_throttle` sau đó liên tục báo thiếu
  `/scan_full`. Khởi động lại riêng node LiDAR dẫn tới `80008004`, tức
  `SL_RESULT_OPERATION_NOT_SUPPORT` do SDK coi kết nối đã mất; scan chưa hồi phục.
- Launch Pi có `respawn=true`, nên driver đang thử kết nối lại tự động. Gateway
  và các node phần cứng còn lại không bị restart trong lượt kiểm tra đó.
- Sửa `app.py` để so sánh thời điểm tạo device node của cả ESP32 và LiDAR với
  thời điểm tạo Docker gateway; nếu USB re-enumerate sau khi gateway tạo, lần mở
  app kế tiếp sẽ tạo lại container với device bind mới. Đã đồng bộ tài liệu này;
  việc sửa auto-rebind không thể tự sửa lỗi cáp/nguồn hoặc thiết bị LiDAR đang
  treo. Cần xác nhận `/scan_full` phục hồi trước khi coi RViz đã hoạt động.
- Đã tạo lại gateway với bind mới nhưng LiDAR vẫn trả `80008004`. `usbreset` cho
  CP2102N serial `f0bf...0014` thất bại; sau đó kernel báo `device not accepting
  address ... error -71`, và USB tree không còn LiDAR (`/dev/robot_lidar` biến
  mất), trong khi ESP32 CP2102 serial `0001` vẫn còn. Điều này xác nhận hiện tại
  LiDAR đã rớt khỏi USB enumeration; cần rút/cắm lại nguồn/cáp USB riêng LiDAR.
  Không reset hub chung vì có thể làm rớt ESP32 và ST-Link cùng lúc.
- Cập nhật script `pi/run_gateway.sh` trên Pi để khớp bản dự án: LiDAR mất thì
  gateway chạy không có node LiDAR, không chặn ESP32/STM32/IMU. Gateway mới đã
  khởi động; log xác nhận ESP32 hợp lệ ở 921600 baud, STM32 khởi tạo STOP qua
  UART 115200 và ICM-20948 trả WHO_AM_I `0xEA`. LiDAR chưa hiện trong `lsusb`,
  nên RViz chưa thể nhận LaserScan cho tới khi cắm lại thiết bị.
- Build `colcon build --symlink-install --packages-select mecanum_robot` thành
  công sau thay đổi kiểm tra USB bind trong `app.py`. Khi cắm lại LiDAR, mở app
  để gateway tự tạo lại bind và bật driver LiDAR; chốt phục hồi khi log báo
  `First LiDAR scan received` và topic RViz `/scan/visual` có dữ liệu.
- Kiểm tra lại sau khi LiDAR được cắm lại: serial `f0bf...0014` xuất hiện đúng
  trên `/dev/robot_lidar`; SLLidar serial `8562FC8BC6E598D1B59598F906C05762`,
  firmware 1.02, health OK. `/scan_full` ổn định 10 Hz; `/scan` sau throttle
  khoảng 7.1 Hz và 360 beams.
- Sau đó khởi động `python3 app.py`: app nhận `/robot/hardware/status` và
  subscriber lệnh STM32 trên Pi; RViz mở Fixed Frame `odom`; controller nhận
  IMU đầu tiên và scan LiDAR đầu tiên. Tần số laptop đo được: `/scan/visual`
  ~7.0 Hz, `/imu/data_raw` ~25 Hz, `/odom` 20 Hz. Telemetry đầu-cuối cho thấy
  ESP32 `IO_BRIDGE_V4_RT`, STM32 `GATEWAY_V3_NAVPWM120_20K_ARMED`, `link_ok=1`, cả hai
  đang `safety_stop=1`/STOP. ICM-20948 hiệu chuẩn xong.
- Pi/laptop vẫn lệch timestamp khoảng 2.7 s trên raw IMU; node timestamp sync
  đóng dấu lại bản sao cho Madgwick, còn `/imu/data_raw` gốc được giữ nguyên.
  Đây là cảnh báo đồng hồ cần theo dõi, dù luồng đã tới controller và filtered
  IMU nhận message.
## Bổ sung hiển thị map tĩnh trong AMCL — 2026-11-01

- Kiểm tra log lần chạy AMCL gần nhất: `map_server` đã nạp thành công
  `~/maps/room_map_normalized.yaml` (612×416, 0,0125 m/cell), lifecycle manager
  đã active cả `map_server` và `amcl`; AMCL nhận map, nhận initial pose
  (0,067; 0,418; -1,571) và tạo laser model. Laptop controller cũng đã nhận
  `/map` và phát snapshot `/map/visual_markers`. Khi bật AMCL, RViz manager đã
  chuyển Fixed Frame sang `map`. Như vậy lỗi không nằm ở file map hay map_server.
- RViz dùng `MarkerArray /map/visual_markers` để hiển thị map; native Map display
  trên `/map` hiện vẫn tắt trong `map_static` do lỗi render từng gặp trên
  WSLg/Mesa. Snapshot marker được publish transient-local. Chưa xác minh hiển
  thị bằng lần chạy GUI sau thay đổi, vì vậy không coi lỗi hiển thị là đã được
  xác nhận khắc phục chỉ từ việc map_server hoạt động.
- Robot model vẫn phụ thuộc TF hợp lệ `map→odom→base_footprint` và
  `/robot_description`; AMCL log đã nhận initial pose nhưng chỉ kiểm tra graph
  sau khi app bị dừng nên không thể xác nhận TF/model trực tiếp ở runtime trong
  lần rà này. Khi chạy lại app, nếu map hiện mà robot chưa hiện thì cần đối chiếu
  `ros2 run tf2_ros tf2_echo map base_footprint` và `/amcl_pose`; không đặt lại
  Fixed Frame về `odom` vì map tĩnh được đặt trong frame `map`.
- Không phát lệnh chạy động cơ. Map source gốc không bị sửa.

## Nav2 không chuyển động sau controller respawn — 2026-11-01

- Log mới cho thấy controller PID 113178 thoát `exit code 1` lúc
  1793482419.35; launch khởi động lại controller PID 113722 sau khoảng 3 giây.
  Node mới mặc định `STOP`, còn dashboard đang giữ `NAV`. Do dashboard chỉ báo
  lệch mode mà không gửi lại quyền `NAV`, mọi `/cmd_vel_safe` bị từ chối liên
  tục (`controller mode is STOP, not NAV`). Đây là nguyên nhân trực tiếp robot
  không chạy dù Nav2 đã nhận goal và lập đường.
- Trong khoảng controller chết/đang respawn, `/scan/local` ngừng cập nhật; log
  costmap báo stale quá 0,75 giây và Collision Monitor loại scan vì timestamp
  nguồn cũ hơn clock node 1,0–1,4 giây. Các cảnh báo stale/abort là hậu quả của
  khoảng gián đoạn, không phải goal bị từ chối bởi planner.
- Đã sửa `dashboard.py`: khi telemetry xác nhận lõi online nhưng mode controller
  khác mode dashboard, dashboard gửi lại `MODE,<mode>` tới controller và MCU,
  giới hạn mỗi 0,5 giây. Khi dashboard đang ở STOP, lệnh đồng bộ cũng là STOP;
  không tự cấp chuyển động nếu người dùng chưa bật Nav2/manual/MIT. Chọn lại mode
  NAV cũng phát lại lệnh.
- Bấm chọn lại mode hiện hành cũng gửi lại MODE, bao gồm NAV; không còn trường
  hợp dashboard trả về sớm và bỏ qua lệnh đồng bộ sau khi process respawn.
- ROS process log của PID 113178 kết thúc ngay sau cảnh báo TF scan, không có
  traceback hay exception. Vì vậy chưa có bằng chứng để kết luận cảnh báo scan
  làm controller crash. Đã đổi node controller sang `output="both"` để lưu
  stdout/stderr cùng lúc vào terminal và log ROS per-process; lần crash kế tiếp
  sẽ giữ traceback để tìm và sửa đúng exception.
- Bản vá mode/launch đã kiểm tra cú pháp Python. `python3 setup.py build` chạy
  thành công, nhưng `colcon build` đứng ở bước ament_python trước khi in lệnh
  setup và bị timeout; chưa xác nhận install tree đã nhận thay đổi. Không đánh
  dấu lỗi crash là đã xử lý triệt để cho đến khi traceback xác định được nguyên
  nhân và colcon hoàn tất.

## AMCL bật nhưng map và robot không thấy trong RViz — 2026-11-01

- Log người dùng xác nhận `map_server` nạp `room_map_normalized.yaml`, phát map
  612×416; AMCL active, nhận initial pose và tạo laser model. RViz manager đổi
  Fixed Frame sang `map`, controller nhận OccupancyGrid và phát MarkerArray.
- Cấu hình chuyển sang AMCL trước đây bật thêm native RViz `Map` display dù
  profile mapping ghi rõ plugin này không tương thích ổn định với WSLg/Mesa; việc
  bật nó có thể gây Global Status/render lỗi. Đã giữ plugin native tắt trong
  `map_static`; lớp `MarkerArray /map/visual_markers` transient-local vẫn hiển
  thị snapshot map đã lưu bằng renderer đã dùng cho SLAM.
- Nếu map hiện nhưng robot model vẫn chưa xuất hiện sau thay đổi, cần xác nhận
  `/amcl_pose` và TF `map→odom→base_footprint`: map_server không tự tạo pose robot;
  AMCL chỉ tạo TF robot sau khi có initial pose và scan có TF hợp lệ. Chưa thể
  xác minh các topic/TF trực tiếp từ lần chạy đã kết thúc.
- ROS package đã được build sau đó; app/Nav2 chưa chạy lại để xác minh map/model
  hiển thị trong RViz. `MarkerArray` vẫn là renderer hiện hành cho AMCL.

## Controller crash ngay khi Nav2 bắt đầu — 2026-11-01

- Log mới đã cung cấp traceback đầy đủ: `on_cmd_vel → _apply_twist_command`,
  dòng tính `raw_mag`, truy cập `raw[0]` trong khi `latest_nav_raw_cmd is None`.
  `/cmd_vel` có thể tới trước bản sao chẩn đoán `/cmd_vel` raw; sau respawn cache
  này cũng bắt đầu rỗng. Đây chính là nguyên nhân crash exit code 1 trước đó.
- Đã sửa `laptop_controller.py`: kiểm tra dữ liệu Twist hữu hạn; xác nhận raw
  command là bộ ba số hữu hạn và còn mới trước khi tính magnitude; raw thiếu/cũ
  được coi là unknown, không dùng để nâng vận tốc hay truy cập None. Khi Twist
  có NaN/Inf, Nav2 bị dừng an toàn.
- Đã thêm handshake PWM cuối cổng điều khiển: sau mỗi lần MODE/respawn hoặc mất
  scan/encoder, controller phát WHEELRPM 0 kèm cap và chỉ cho phép Nav2 chạy lại
  khi STM32 gửi telemetry mới xác nhận firmware `GATEWAY_V3_NAVPWM120_20K_ARMED`,
  cap ≥120, PWM ≥20 kHz, link tốt và safety_stop đã nhả. Firmware giới hạn cap
  tối thiểu 120 và đổi fw tag để phiên bản cũ không thể vượt qua handshake.
- `python3 -m py_compile` và `colcon build --symlink-install --packages-select
  mecanum_robot` đã thành công. Sketch STM32 đã biên dịch với BluePill F103C8
  sang `/tmp/mecanum-stm32-armed`; chưa nạp lên ST-Link vì nếu goal/dashboard
  Nav2 còn hoạt động, lệnh đang giữ có thể làm robot chạy lại sau khi MCU reboot.
- Khi controller crash, node mới khởi động ở STOP làm Nav2 goal tiếp tục gửi
  lệnh trong lúc `/scan/local` dừng, dẫn tới timeout costmap, collision monitor
  bỏ scan và goal abort. Dashboard đã có cơ chế gửi lại mode khi telemetry báo
  lệch; cần xác nhận lại sau build/app restart.
- Log cũng ghi một lần STM32 telemetry báo `nav_pwm_active=0`, `PWM=[0,0,0,0]`
  và các lần sau báo PWM ~129–130. Cần đọc trạng thái thực sau khởi động lại;
  log này không chứng minh robot vật lý đã di chuyển.

### Nạp và xác nhận firmware interlock PWM — 2026-11-01

- Xác nhận app/Nav2 không chạy cục bộ; Pi chỉ còn hardware gateway. Dừng gateway
  có kiểm soát để gửi STOP, nạp binary mới qua ST-Link tại `0x08000000`, OpenOCD
  trả `** Verified OK **`, sau đó khởi động lại gateway.
- Telemetry STM32 sau khi khởi động báo
  `fw=GATEWAY_V3_NAVPWM120_20K_ARMED`, `mode=0`, `link_ok=1`, `safety_stop=1`,
  `nav_pwm_active=0`, cap 130. Đây là trạng thái dừng mặc định an toàn; firmware
  mới đã được xác nhận trên board.
- ROS controller đã build thành công; chưa chạy lại app/Nav2 và chưa thử chuyển
  động trên robot. Khi Nav2 được bật, controller sẽ arm cap bằng lệnh 0 RPM,
  chờ telemetry xác nhận, rồi mới thả lệnh vận tốc.

## Costmap Nav2 cảnh báo inflation radius nhỏ hơn footprint — 2026-11-01

- Log từng báo `inflation_radius=0.10 m` nhỏ hơn inscribed radius `0.16 m`, trong
  khi source trước đó dùng `0.32 m`; cả hai đều không khớp mục tiêu costmap gọn.
- Đặt inflation local và global về `0.16 m`, mức nhỏ nhất phù hợp footprint đã
  khai báo. YAML đã đọc lại qua đường dẫn `install/.../config/nav2_params.yaml`
  và xác nhận cả hai giá trị là `0.16`. Do `--symlink-install`, thay đổi YAML
  được phản ánh trực tiếp trong install tree; cần khởi động lại Nav2 để nạp.


## 2026-11-19 — ADR-041 (an toàn Nav2)
- Global costmap có lại LiDAR (≤ 2.5 m) + voxel camera/YOLO khi camera_3d ⇒ planner đổi đường quanh vật cản mới.
- `laptop_controller` `nav_person_slowdown` (mặc định False): YOLO thấy người gần ⇒ SpeedLimit Nav2 tối đa 40 % trong 2 s; chỉ giảm, cap STM32 không đổi.


## 2026-11-20 — ADR-046/047
- Lái tay có PID: thanh PWM = trần tốc độ bánh (100 ≈ 30 rpm), duty tới 200, sàn 140 (trước: thanh 100 ghim duty 120 < ngưỡng khởi động ⇒ bánh đứng).
- IMU/encoder: QoS depth 25/10 + timestamp IMU giữ khoảng cách mẫu Pi (Madgwick dt đúng).
