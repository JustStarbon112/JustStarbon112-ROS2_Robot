# Xe tự hành Mecanum — ROS 2 Humble

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![GitHub](https://img.shields.io/badge/GitHub-JustStarbon112%2FJustStarbon112--ROS2--Robot-181717?logo=github)](https://github.com/JustStarbon112/JustStarbon112-ROS2_Robot)

> Repository nghiên cứu và phát triển robot mecanum 4 bánh tự hành trong nhà, xây dựng trên ROS 2 Humble.

Dự án kết hợp điều khiển thời gian thực, cảm biến LiDAR/IMU/camera, lập bản đồ–định vị–điều hướng và trợ lý AI tiếng Việt chạy cục bộ trên máy tính điều khiển.

## Contributors

Đây là dự án được thực hiện bởi **hai đồng nghiên cứu và đồng phát triển**:

- **[MinhQuan1411](https://github.com/MinhQuan1411)** — nghiên cứu, phát triển và tích hợp ROS 2, firmware, gateway, điều khiển, perception/AI và tài liệu kỹ thuật.
- **[JustStarbon112](https://github.com/JustStarbon112)** — nghiên cứu, đồng phát triển hệ thống, quản lý repository và phát hành mã nguồn trên GitHub.

Hai thành viên cùng tham gia vào quá trình nghiên cứu, thiết kế, triển khai, kiểm thử và hoàn thiện dự án.

## Mục tiêu

Robot có thể:

- di chuyển đa hướng bằng cơ cấu **Mecanum 4 bánh**;
- nhận dữ liệu từ encoder, IMU, LiDAR và camera;
- dựng bản đồ bằng SLAM Toolbox, định vị bằng AMCL và tự hành với Nav2;
- nhận biết vật cản bằng camera + LiDAR trên laptop;
- hỗ trợ lệnh tiếng Việt tự nhiên và điều khiển bằng giọng nói thông qua các lớp an toàn của hệ thống.

## Kiến trúc hệ thống

```text
Robot
├── ESP32       : cảm biến khoảng cách, encoder và interlock an toàn
├── STM32       : điều khiển 4 động cơ, PID và watchdog
├── Raspberry Pi: gateway ROS 2 ↔ serial, IMU, LiDAR và camera
└── Laptop      : odometry, EKF, SLAM/AMCL, Nav2, RViz, dashboard và AI
```

Nguyên tắc chính:

- **Raspberry Pi chỉ là gateway**, không chạy AI hay thuật toán nặng.
- **AI và xử lý cấp cao chạy trên laptop**, tận dụng GPU nếu có.
- Video camera đi qua HTTP; dữ liệu điều khiển và telemetry dùng ROS 2/DDS.
- AI không gửi lệnh trực tiếp xuống serial. Mọi lệnh đều đi qua controller, mode arbiter và các lớp safety hiện có.
- Các tính năng mở rộng mặc định tắt để không làm thay đổi hành vi nền của robot.

## Tính năng chính

| Nhóm | Nội dung |
|---|---|
| Điều khiển | Điều khiển tay, tay cầm, deadman, giới hạn tốc độ, watchdog và safety stop |
| Động học | Mô hình Mecanum, encoder odometry, PID tốc độ và hiệu chỉnh từng bánh |
| Ước lượng trạng thái | IMU ICM-20948, Madgwick và robot_localization EKF |
| Bản đồ & định vị | SLAM Toolbox, map editor, AMCL và quản lý bản đồ |
| Tự hành | Nav2, costmap, Collision Monitor, goal và waypoint |
| Nhận thức | Camera–LiDAR fusion, YOLO, depth 3D và phát hiện vật cản tùy chọn |
| AI tiếng Việt | Nhận lệnh, hỏi đáp cảm biến, tìm vật và voice pipeline local tùy chọn |
| Giao diện | Dashboard PyQt5, RViz2 và các công cụ đo/hiệu chuẩn |

## Bắt đầu nhanh

### Yêu cầu

- Ubuntu 22.04/WSL2 và ROS 2 Humble trên laptop.
- Raspberry Pi 4 kết nối với ESP32, STM32, IMU, LiDAR và camera.
- Mạng giữa laptop và robot đã được cấu hình theo [`tools/TUNNEL.md`](tools/TUNNEL.md).

### Cài đặt và kiểm tra

```bash
./scripts/install_dependencies.sh
./run_robot.sh --check
```

### Chạy hệ thống

```bash
# Chế độ đầy đủ theo các tùy chọn đã cấu hình
./run_robot.sh

# Chế độ nhẹ để kiểm tra AMCL/Nav2
./run_robot.sh --lite

# Lái tự do, không chạy SLAM/AMCL/Nav2
./run_robot.sh --free

# Lái tự do kèm trợ lý AI và giọng nói
./run_robot.sh --free-ai

# Dừng các tiến trình robot còn lại trên laptop
./run_robot.sh --stop
```

Triển khai mã nguồn lên Raspberry Pi bằng:

```bash
./scripts/deploy_to_pi.sh
```

Không chạy đồng thời nhiều dashboard/controller cho cùng một robot. Trước khi thử động cơ, phải kiểm tra E-stop, watchdog, chiều encoder và kê bánh theo hướng dẫn an toàn trong tài liệu.

## Cấu trúc repository

```text
app.py                         # entry point dashboard
run_robot.sh                   # launcher và các chế độ chạy
src/mecanum_robot/             # ROS 2 package: gateway, controller, odometry, Nav2, UI
src/mecanum_ai/                # perception, depth, YOLO và trợ lý AI
firmware/                      # firmware ESP32 và STM32
pi/                            # service/gateway dành cho Raspberry Pi
config/                        # cấu hình robot, EKF và Nav2
launch/                        # các launch file ROS 2
scripts/                       # cài đặt, deploy, đo và hiệu chuẩn
docs/                          # mục tiêu, trạng thái, quyết định và kế hoạch kỹ thuật
```

## Trạng thái dự án

Mã nguồn, các bài kiểm thử phần mềm và quy trình build đã được tổ chức cho repository công khai. Một số phần runtime trên Pi, Nav2 và nghiệm thu vật lý vẫn cần được kiểm tra theo từng phiên chạy thực tế; vì vậy repository hiện là **bản nghiên cứu/phát triển đang tiếp tục hoàn thiện**, không phải cam kết rằng mọi kịch bản phần cứng đã được nghiệm thu đầy đủ.

Theo dõi trạng thái mới nhất tại [`docs/STATUS.md`](docs/STATUS.md). Các quyết định kiến trúc nằm trong [`docs/DECISIONS.md`](docs/DECISIONS.md), còn nhật ký thay đổi ở [`docs/CHANGELOG.md`](docs/CHANGELOG.md).

## Tài liệu quan trọng

- [`AGENTS.md`](AGENTS.md) — quy trình và các nguyên tắc bất biến của dự án.
- [`docs/GOAL.md`](docs/GOAL.md) — mục tiêu và tiêu chí hoàn thành.
- [`docs/STATUS.md`](docs/STATUS.md) — trạng thái, blocker và việc tiếp theo.
- [`docs/DECISIONS.md`](docs/DECISIONS.md) — các quyết định kiến trúc đã chốt.
- [`docs/PLAN_CAMERA_LIDAR_AI.md`](docs/PLAN_CAMERA_LIDAR_AI.md) — kế hoạch camera, LiDAR và AI.
- [`docs/CAMERA_DIAGNOSIS.md`](docs/CAMERA_DIAGNOSIS.md) — chẩn đoán camera và các bước kiểm tra phần cứng.
- [`firmware/README.md`](firmware/README.md) — firmware và quy trình nạp mạch.

## An toàn và phạm vi

Robot có động cơ và có thể tự di chuyển. Chỉ thử nghiệm trong khu vực an toàn, có người giám sát và có nút dừng khẩn vật lý. Watchdog và phần mềm không thay thế E-stop.

Pi không chạy LLM, YOLO hay các model AI nặng. Không sử dụng API cloud cho pipeline AI chính; các module AI được thiết kế để chạy local trên laptop và chỉ hoạt động khi được bật rõ ràng.
