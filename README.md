# Xe tự hành Mecanum — ROS 2 Humble

> **Agent hoặc người mới vào repo: đọc [`AGENTS.md`](AGENTS.md) TRƯỚC KHI sửa bất cứ thứ gì.**
> Mục tiêu cuối cùng: [`docs/GOAL.md`](docs/GOAL.md) ·
> Trạng thái hiện tại: [`docs/STATUS.md`](docs/STATUS.md) ·
> Nhật ký thay đổi: [`docs/CHANGELOG.md`](docs/CHANGELOG.md) ·
> Quyết định kiến trúc: [`docs/DECISIONS.md`](docs/DECISIONS.md) ·
> Kế hoạch kỹ thuật: [`docs/PLAN_CAMERA_LIDAR_AI.md`](docs/PLAN_CAMERA_LIDAR_AI.md) ·
> Đặc tả costmap SAS: [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](docs/SAS_COSTMAP_PREVIEW_SPEC.md)

Workspace này tích hợp Raspberry Pi gateway I/O, ESP32 cảm biến/encoder, STM32 điều
khiển bốn động cơ, camera USB, SLAMTEC C1, SLAM Toolbox, RViz2 và giao diện PyQt5.
Mọi thuật toán cấp cao đều chạy trên laptop Ubuntu.

## Kiến trúc đã chốt

```text
Ubuntu laptop/WSL (app.py: dashboard, điều khiển, odometry,
                   Madgwick + robot_localization EKF, SLAM/Nav2, RViz2)
             │ Wi-Fi, ROS_DOMAIN_ID=17
             ▼
Raspberry Pi 4 — quan@192.168.137.67
  ├─ ROS↔serial bridge → USB ESP32 (4 ultrasonic + servo + 4 encoder)
  ├─ ROS↔serial bridge → GPIO UART ↔ STM32 PA10/RX, PA9/TX
  ├─ ICM-20948         → GPIO I2C-1, /imu/data_raw (25 Hz; accel + gyro)
  ├─ ST-Link/V2        → SWD STM32 PA13/PA14 (chỉ nạp/debug)
  ├─ camera driver     → JPEG ROS topic (tùy chọn, tắt mặc định)
  └─ LiDAR driver      → /scan
```

Trên laptop, `imu_timestamp_sync` giữ nguyên `/imu/data_raw` để chẩn đoán và
đóng dấu bản sao `/imu/data_raw_local` theo đồng hồ laptop trước khi đưa vào
Madgwick/EKF. Điều này bảo vệ TF khỏi clock skew giữa Pi và laptop; đồng bộ NTP
giữa hai máy vẫn được khuyến nghị.

Pi chỉ chuyển tiếp dữ liệu thiết bị và chuyển tiếp cờ khóa an toàn từ ESP32
sang STM32, không để tín hiệu dừng phải đi vòng qua Wi-Fi. Pi không tính odometry,
không tránh vật cản, không chọn hướng và không chạy SLAM. PID tốc độ motor/watchdog
nằm ở STM32 và quyết định dừng khẩn nằm ở ESP32.

LiDAR là tùy chọn khi khởi động gateway: nếu `/dev/robot_lidar` vắng mặt,
gateway vẫn chạy ESP32, STM32 và IMU, đồng thời tắt riêng node LiDAR. ESP32,
`/dev/serial0` (STM32) và `/dev/i2c-1` (IMU) vẫn là các thiết bị bắt buộc.

STM32 dùng nguồn ổn định riêng; ST-Link không phải nguồn vận hành của robot. Không
nối ESP32 GPIO5 vào PA10.

IMU hiện cấu hình là ICM-20948: `VCC→3.3V`, `GND→GND`, `SDA→GPIO2/chân 3`,
`SCL→GPIO3/chân 5`, `AD0→GND` (địa chỉ `0x68`), và `NCS` phải ở mức HIGH/3.3V
để chọn I2C. Driver `icm20948` publish ở frame `imu_link`, tần số cấu hình 25 Hz;
giữ robot đứng yên khoảng 12 giây lúc khởi động để hiệu chuẩn gyro. Chỉ dùng thông
tin chân này nếu đúng module ICM-20948 đang lắp.

## Chạy bằng duy nhất một lệnh

**Đủ tính năng (AI + camera 3D + YOLO + giọng nói), tự cài cái còn thiếu:**

```bash
./run_robot.sh                # kiểm/cài apt ROS, venv AI, model depth/YOLO/giọng nói, build, rồi mở app
./run_robot.sh --check        # chỉ kiểm/cài, không mở app
./run_robot.sh --yoloe        # YOLOE từ vựng trong nhà (thùng carton, giày, cáp…) — export lần đầu ~10 phút
./run_robot.sh --metric-depth # depth Metric-Indoor (ADR-033)
./run_robot.sh --no-ai --no-yolo --no-3d --skip-build   # tắt từng phần
./run_robot.sh --stop         # dừng mọi tiến trình robot còn sót trên laptop
./run_robot.sh --slam-voxel --mapping                 # ADR-079: gộp camera+LiDAR vào map khi Lưu (opt-in)
./run_robot.sh --slam-voxel --voxel-global --mapping  # ADR-080: global costmap Static → Voxel → Inflation
```

**Chỉ nhận giọng của bạn (ADR-112/113):** đăng ký voiceprint một lần, sau đó bật `MECANUM_SPEAKER_ID=auto` (mặc định auto bật khi có profile):

```bash
# 1) đăng ký từng câu (Enter để ghi, 3 giây/câu, tự cắt im lặng)
~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/enroll_speaker.py --guided

# 2) thử nhanh (không cần robot/AI): in score + ACCEPT/REJECT
~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/test_speaker.py --repeat 5

# 3) chọn ngưỡng từ đo thật: nhiễu nền + giọng người khác → lưu vào profile
~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/calibrate_speaker.py --noise 8 --save

# 4) chạy app — voice_node tự dùng ngưỡng đã lưu trong profile
./run_robot.sh
```

Công cụ đo môi trường (không gửi audio đi đâu):

```bash
~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/capture_voice_dataset.py --mode background --seconds 60 \
  --out debug_out/voice_tune/background
~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/eval_voice_params.py \
  --data debug_out/voice_tune --out debug_out/voice_tuning
```

Nếu chưa có profile/model, speaker ID tự tắt và voice vẫn chạy như cũ. Không gửi audio/voiceprint lên Internet.
Không truyền flag ⇒ app y hệt hiện trạng. `--voxel-global` bắt buộc đi kèm `--slam-voxel` (thiếu ⇒ exit 2) và đọc
`/slam/voxel_projected_cloud` do node ADR-079 phát — không đưa depth camera raw vào global costmap (ADR-048).
Map lưu ra `<tên>_voxel.yaml/.pgm`, map gốc không bị ghi đè, không tự nạp vào AMCL/Nav2.
Ollama (`qwen2.5:0.5b`) chạy trên Windows — script chỉ kiểm và cảnh báo. Model này là text-only nên các câu cần ảnh dùng YOLO/LiDAR thay vì gửi ảnh. Cách cũ `python3 app.py` (không AI) vẫn dùng được.
`map_change` mặc định TẮT để giảm CPU; chỉ bật bằng `MECANUM_MAP_CHANGE=1`.

Sau khi cài phụ thuộc và triển khai workspace lên Pi lần đầu:

```bash
cd /home/minhquan/DoAn_XeTuHanh_ROS2
python3 app.py
```

`app.py` tự mở dashboard 1920×1080, RViz2 2D và node tay cầm trên laptop; cửa sổ
robot 3D mở/đóng riêng bằng nút dashboard. App kiểm tra gateway Pi qua SSH, sau đó
thử đọc `/robot/hardware/status` và subscriber lệnh STM32 qua Fast DDS để chẩn đoán.
Nếu probe không thấy endpoint, app chỉ cảnh báo rồi vẫn mở dashboard/controller;
nó không tự restart gateway hoặc `hardware_bridge`, vì thao tác đó reset UART ESP32
và gửi trạng thái STOP/PID mặc định tới STM32. Trạng thái thiết bị và khả năng đi
qua đường lệnh cần được xác nhận trong dashboard trước khi cho robot chạy.

RViz 2D hiển thị robot/joint state và scan LiDAR trực tiếp. Trạng thái ESP32,
STM32, IMU và LiDAR xem trong dashboard; RViz không chèn nhãn trạng thái cạnh
robot hoặc nhãn vào các điểm scan. RViz chỉ hiển thị scan, map/costmap, đường đi
và route đã lưu theo các display đang bật.

### Costmap Studio (offline, ADR-067/068)

```bash
ros2 run mecanum_robot costmap_studio --map ~/maps/room_map_normalized_4x.yaml
```

Cửa sổ riêng này chỉ chỉnh working copy của bản đồ, vẽ **Lớp chi phí ảo** cho
`nav2_virtual_layer` và xem trước costmap bằng nút `XEM TRƯỚC COSTMAP` hoặc `Ctrl+P`.
Tab costmap có **hai nhóm điều chỉnh riêng** (ADR-074):

- `LỚP INFLATION TĨNH — SAU SLAM (RViz)`: `inscribed_radius_m`,
  `inflation_radius_m`, `cost_scaling_factor` (thêm `local`/`MPPI` ở phần nâng cao).
- `LỚP CHI PHÍ ẢO + INFLATION — SHERIF FATHEY`: `virtual_inflation_radius_m`,
  `virtual_cost_scaling_factor`.

Giảm radius hoặc tăng `cost_scaling_factor` của nhóm nào thì vùng chi phí của nhóm đó
co lại, không làm đổi nhóm kia. Preset mặc định `Zip Hybrid (k=3.0, r=0.34)` kế thừa
cấu trúc `static → obstacle → inflation`; `resolution` luôn lấy theo map đang mở.
Nút Làm sạch xóa cả chi tiết ngoài tường bao (checkbox mặc định bật); nút
Chuẩn hóa 2D làm tường tĩnh mỏng hơn (`3 cm`, tối đa `45%`, có guardrail).
Màu: static + inflation tĩnh giữ đúng RViz `254` purple, `253` cyan,
`1..252` gradient `(v,0,255-v)`, `255` xám xanh, cost `0` nền xám. Mọi hình ảo —
kể cả line/circle/polygon mở — dùng **Virtual Distinct** (`254` magenta-pink,
`253` cam, `200` hổ phách, `128` lime, `50` xanh ngọc), kể cả halo inflation của
`254`. Vùng chồng lấp có hatch trắng; `253/200/128/50` là overlay cố định.
Map demo `~/maps/static_virtual_author_demo_20261127/` dùng cùng palette này.
`rviz_only` vẫn có trong profile để đối chiếu file zip. Dashboard/RViz runtime giữ
LUT dùng chung cũ; đổi màu/tách inflation runtime cần ADR + quyền xác minh riêng.

Lưu ghi bản mới vào `~/.config/mecanum_robot/nav2_costmap_studio/<tên_map>/`,
không ghi đè `~/maps`; tool không gửi goal, không publish `cmd_vel`, không reload
plugin và không restart AMCL/Nav2. Runtime vẫn **NOT VERIFIED** cho tới khi được
xin phép riêng. Bằng chứng trích xuất zip/palette: `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md`.

Dashboard và các tiến trình ROS của laptop dùng domain 17, Discovery Server
`10.200.0.1:11812` và `tools/fastdds/laptop.xml`. `MECANUM_DISCOVERY_SERVER`
có thể đổi endpoint đồng bộ cho app; không chạy ROS laptop bằng multicast mặc
định khi gateway Pi đang kết nối Discovery Server qua SSH TUN.

Telemetry encoder ESP32 dùng DDS `RELIABLE` depth 1. Publisher Pi mới phát
telemetry STM32 và status gateway với `RELIABLE` depth 1; subscriber laptop dùng
BEST_EFFORT để tương thích cả image Pi cũ. Nếu Pi vẫn báo UART ESP32/STM32 còn dữ liệu
nhưng laptop không nhận frame trong 2,5 giây, controller sẽ nối lại subscriber
DDS theo chu kỳ giới hạn; trong thời gian mất encoder, odometry vẫn về 0 và yaw
được giữ an toàn. Việc nối lại subscriber không reset gateway/MCU và không phát
lệnh chạy bánh.
Khi mở lại cổng USB ESP32, gateway chờ 750 ms trước khi gửi cấu hình hoặc
`GETCFG`; firmware V4 cần khoảng 600 ms để khởi động sau reset do mở cổng. Nếu
gateway báo `esp32_port_open=true` nhưng `esp32_connected=false`, nghĩa là không
có telemetry hợp lệ từ UART, không chỉ là lỗi trạng thái hiển thị ROS. Xác minh
baud firmware đang nạp và baud gateway khớp nhau; không rút/mở cổng hoặc restart
gateway khi chưa xác nhận trạng thái robot an toàn.
Bridge hiện tự dò các baud đã dùng trong dự án nếu UART có dữ liệu nhưng không
parse được frame ESP32; nếu mất telemetry quá 8 giây, nó gửi `STOP` tới STM32 rồi
mở lại riêng UART ESP32 có giới hạn thời gian hồi phục.

**Cập nhật Pi 2026-10-31:** gateway từng báo cổng ESP32 mở và UART có dữ liệu,
nhưng telemetry JSON biến mất. `hardware_bridge.py` hiện chờ ESP32 boot, tự dò
baud `921600/115200/460800/230400` nếu không parse được telemetry, khóa tốc độ
đầu tiên nhận frame `src=esp32`, gửi lại cấu hình an toàn, và nếu mất telemetry
liên tục hơn 8 giây thì gửi `STOP` cho STM32 rồi phục hồi riêng UART ESP32 (giới
hạn một lần mỗi 30 giây). Sau triển khai, hai lần đọc cách nhau 20 giây đều xác
nhận `esp32_connected=true`, `esp32_baud=921600`, `esp32_fw=IO_BRIDGE_V4_RT`,
age khoảng 20 ms, `esp32_uart_recovery_count=0`; STM32 cũng online. Đây là kiểm
tra ổn định trong phiên hiện tại; watchdog giúp tự phục hồi nếu lỗi tái diễn,
nhưng không thể bảo đảm lỗi nguồn/cáp/bo mạch vật lý sẽ không xảy ra.
Khi mapping bằng tay cầm, UDP bridge chỉ phát trạng thái mới nhất ở 50 Hz dù
Windows gửi nhiều gói hơn; gamepad cũng chặn lệnh vận tốc ở 50 Hz trước khi
controller chuyển thành lệnh motor. Điều này tránh bão lệnh serial làm robot
giật hoặc khựng khi SLAM và RViz đang xử lý dữ liệu.
SLAM và Nav2 **không** tự chạy — chúng được bật/tắt từ tab
**Bản đồ & Điều hướng** trong dashboard. Container gateway dùng chính sách
`unless-stopped`, nên tự chạy lại sau khi Raspberry Pi hoặc Docker reboot.
Khi đóng giao diện, dashboard gửi `STOP` trước khi dừng các tiến trình trên laptop.

Chỉ cần chạy trên terminal Ubuntu của laptop:

```bash
cd /home/minhquan/DoAn_XeTuHanh_ROS2
python3 app.py
```

Muốn chủ động không tự kiểm tra/khởi động Pi, dùng
`MECANUM_AUTO_START_PI=0 python3 app.py`.

Muốn thử toàn bộ phần cứng cắm trực tiếp trên máy Ubuntu:

```bash
MECANUM_HARDWARE_MODE=local python3 app.py
```

### Đo và hiệu chuẩn 8 hướng Mecanum

`scripts/calibrate_mecanum_8_directions.py` là node ROS 2 độc lập: nó publish
thẳng `/robot/bridge/stm32/tx`, cấu hình relay RPM cục bộ qua
`/robot/bridge/pi/tx`, và đọc telemetry STM32 cùng encoder counts ESP32,
không cần chạy `app.py` hay `state_estimation.launch.py`. Gateway Pi và tunnel /
Fast DDS vẫn phải hoạt động. Công cụ kiểm tra có đúng gateway subscriber và
không có controller khác đang publish lệnh STM32; nếu không đạt thì dừng trước
khi phát lệnh. Hai lượt đo gồm PWM chẩn đoán 255 và PWM cân trim 180; mặc định
20 giây mỗi hướng, nghỉ 5 giây giữa các lượt. Từ encoder counts, CPR từng bánh và đường kính
bánh, công cụ tính quãng đường/tốc độ từng bánh, rồi đề xuất trim tối đa ±10.
Report lưu tại `/tmp/mecanum_8_direction_calibration.json`.

Chỉ chạy khi robot được kê chắc, bốn bánh rời sàn, và `app.py`/controller đã tắt.
Đặt biến DDS laptop theo cấu hình dự án rồi chạy trực tiếp script:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=17 ROS_LOCALHOST_ONLY=0
export ROS_DISCOVERY_SERVER=10.200.0.1:11812
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/fastdds/laptop.xml"
python3 scripts/calibrate_mecanum_8_directions.py
```

Để chạy cả đo, tính trim, xác minh 8 hướng và chỉ lưu cấu hình sau khi xác minh đạt:

```bash
python3 scripts/calibrate_mecanum_8_directions.py --apply-trim
```

`--apply-trim` chỉ lưu sau khi đủ telemetry, PWM feedback, encoder chuyển động và
lượt kiểm tra kín vòng đạt. Công cụ gửi trực tiếp MODE/PWM/STOP tới STM32; nếu
mất phản hồi thì dừng và ghi report. Khi hiệu chuẩn, PID gains và trim được nạp
trực tiếp từ report/config; cấu hình lưu tại
`~/.config/mecanum_robot/wheel_pid.json` để app nạp ở lần chạy tiếp theo. Trim
từ bánh quay tự do là bước đầu; xác nhận lại quãng đường trên sàn ở tốc độ thấp
trước khi dùng cho Nav2.

STM32 được gateway cấu hình `TEL,500` (2 Hz), nên bộ đo dùng freshness 1,25 giây
và chỉ tính mỗi frame telemetry một lần. Ngưỡng ngắn hơn chu kỳ 500 ms có thể báo
mất kết nối giả giữa hai frame.

Để áp dụng candidate và chạy thêm lượt xác minh điều khiển kín vòng ở 35 RPM
(cũng 8 hướng, theo thời lượng `--seconds`), dùng `--apply-trim`. ESP32 đã chuẩn hóa
chiều encoder theo `esp32_encdir`; vì vậy `encoder_polarity` của controller và Pi
relay phải là `[1,1,1,1]`. Không áp dụng lại `[-1,1,-1,1]`, nếu không FL/RL bị đảo
dấu lần hai và vòng PID có thể bão hòa. Trim từ bánh rời sàn cần được xác nhận lại
quãng đường thực trên mặt sàn ở tốc độ thấp.

Nếu STM32 online nhưng `control_kind=0`, PWM/RPM bằng 0, tool sẽ dừng và không
lưu trim. Lúc đó phải khôi phục xác nhận lệnh PWM tại STM32 trước; không bỏ qua
interlock hoặc xem telemetry encoder đứng yên là kết quả cân chỉnh hợp lệ.

## Chế độ chạy và mạng

Workspace hiện có entrypoint gốc `app.py`. Các hướng dẫn dùng `app2.py`/`app3.py`
ở ghi chú cũ không áp dụng cho bản source hiện tại (không có hai file đó trong repo).
Chạy một `app.py` trên máy laptop đang sở hữu robot; không mở thêm `core.launch.py`
hoặc controller/EKF thứ hai bằng tay. Với WSL2, tunnel và Fast DDS Discovery Server
cần được cài trước theo [tools/TUNNEL.md](tools/TUNNEL.md). Thông tin khôi phục và
những vị trí dữ liệu cần backup xem [PROJECT_STATE_AND_RECOVERY.md](PROJECT_STATE_AND_RECOVERY.md).

## Thiết lập lần đầu

Trên Ubuntu 22.04:

```bash
./scripts/install_dependencies.sh
```

Raspberry Pi thực tế đang chạy Debian 13/Python 3.13, không phù hợp để cài trực tiếp
ROS 2 Humble binary. Script sau đồng bộ dự án và build container Humble ARM64 bằng
Docker đã có sẵn trên Pi:

```bash
./scripts/deploy_to_pi.sh
```

### Firmware source và firmware đang chạy

Source firmware hiện có trong repo:

1. ESP32: `firmware/ESP32_IO_BRIDGE_V4/ESP32_IO_BRIDGE_V4.ino`.
2. STM32: `firmware/STM32_Mecanum_GATEWAY_V3/STM32_Mecanum_GATEWAY_V3.ino`.

Trạng thái STM32 được xác nhận ngày 2026-11-01: đã nạp sketch
`GATEWAY_V3_NAVPWM120_20K_ARMED` qua ST-Link V2 trên Raspberry Pi; OpenOCD báo
`Verified OK` và reset target thành công. Pi không nhận topic telemetry qua DDS
trong lượt kiểm tra đó, nên chưa xác nhận firmware qua ROS hoặc tiếng động/lực
kéo thực tế trên bánh. Sau lần nạp này, dùng telemetry `fw`, `nav_pwm_active`,
`nav_pwm_limit` và `pwm_hz` để xác nhận trạng thái khi gateway/DDS hoạt động.

Không dùng ESP32 V3 trong cấu hình mới vì bản đó còn chạy thuật toán tránh vật cản
trên vi điều khiển. Khi cần xác minh firmware, kiểm tra ESP32 báo `IO_BRIDGE_V4_RT`
và STM32 báo `GATEWAY_V3_NAVPWM120_20K_ARMED` trong telemetry.

Sau khi deploy lần đầu, bật UART/I2C và cài tên thiết bị ổn định trên Pi rồi reboot:

```bash
ssh -t quan@192.168.137.67 'cd ~/DoAn_XeTuHanh_ROS2 && ./pi/setup_pi_host.sh'
ssh -t quan@192.168.137.67 'sudo reboot'
```

Nên cấu hình SSH key để `app.py` không hỏi mật khẩu:

```bash
test -f ~/.ssh/id_ed25519.pub || ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519
ssh-copy-id -i ~/.ssh/id_ed25519.pub quan@192.168.137.67
```

Gateway dùng trực tiếp `docker build`/`docker run`, không yêu cầu plugin
`docker compose` trên Raspberry Pi.

Trên Pi, bật GPIO UART và tắt serial console. Với Raspberry Pi OS có thể dùng
`sudo raspi-config` → Interface Options → Serial: login shell **No**, serial hardware
**Yes**. Sau đó reboot và kiểm tra `/dev/serial0`.

Thêm user vào nhóm thiết bị rồi đăng nhập lại:

```bash
sudo usermod -aG dialout,video quan
```

Chạy `scripts/check_devices.sh`, điền VID/PID thật vào
`src/mecanum_robot/config/99-mecanum-robot.rules.example`, sau đó cài rule bằng quyền
root. Không dùng cố định `/dev/ttyUSB0` vì thứ tự ESP32 và LiDAR có thể đổi sau reboot.

Thiết bị được ghi nhận ở lần kiểm tra trước trên Pi (không bảo đảm trạng thái hiện tại):

- `/dev/ttyUSB1`: ESP32 CP2102 serial `0001` (đã đọc được JSON firmware cũ).
- `/dev/ttyUSB0`: SLAMTEC C1 CP2102N serial `f0bf...0014`.
- ST-Link/V2 USB `0483:3748`: OpenOCD đã nhận Cortex-M3 STM32F103 qua SWD; thiết bị này không tạo `/dev/tty*`.
- `/dev/video0`: camera Jieli UVC, MJPEG đến 1920×1080@30 fps.
- `/dev/serial0`: GPIO UART dùng cho STM32 PA9/PA10.
- `/dev/i2c-1`: ICM-20948 địa chỉ `0x68` sau khi bật `dtparam=i2c_arm=on` và reboot.

## Hiệu chuẩn camera↔LiDAR (không cần checkerboard, không thao tác trong app)

Đã hiệu chuẩn sẵn ngày 2026-11-14 (ADR-014) — dashboard **không có nút hiệu chuẩn**, chỉ cần bật
“Hiển thị điểm LiDAR lên ảnh” để xem chấm LiDAR chồng lên ảnh camera.

| Đại lượng | Giá trị | Đo bằng |
|---|---|---|
| Ống kính trước tâm quét LiDAR | 7.38 cm | LiDAR đo tấm xốp − khoảng cách ống kính→tấm 28 cm |
| Lệch ngang | 0 cm | camera thẳng hàng trước LiDAR |
| Tiêu cự / góc nhìn ngang | 627 px / 54.1° | LiDAR đo 2 mép một vật phẳng, ảnh cho cột 2 mép |
| Camera xoay | +8.3° sang trái | cùng phép đo |

Giá trị nằm ở `~/.config/mecanum_robot/camera_intrinsics.yaml`, `camera_lidar_extrinsics.yaml`
(bản sao mặc định: `src/mecanum_robot/config/`). Nếu camera bị chỉnh lại góc, hiệu chuẩn lại khi
robot đứng yên, một vật phẳng sáng ở 0.6–1.5 m với cả hai mép nằm trong ảnh:
`python3 scripts/calibrate_camera_lidar.py --snapshot http://<gateway>:8080/snapshot --tx 0.0738 --ty 0 --write`.

## Xem và sửa code bằng VS Code

- **Mã nguồn chính nằm trên laptop (WSL).** Trong VS Code trên Windows cài extension **WSL**,
  rồi `Ctrl+Shift+P` → *WSL: Connect to WSL* → *Open Folder* `/home/minhquan/DoAn_XeTuHanh_ROS2`
  (hoặc gõ `code .` trong terminal Ubuntu tại thư mục dự án).
- **Xem bản đang chạy trên Pi:** cài extension **Remote - SSH** → *Remote-SSH: Connect to Host…*
  → chọn `raspberry-robot` (đã khai báo trong `C:\Users\Admin\.ssh\config`, dùng key
  `wsl_pi_tunnel`, không cần mật khẩu) → *Open Folder* `/home/quan/DoAn_XeTuHanh_ROS2`.
  Bản trên Pi bị `scripts/deploy_to_pi.sh` ghi đè (`rsync --delete`), nên **chỉ sửa trên laptop**
  rồi deploy; sửa trực tiếp trên Pi sẽ mất ở lần deploy sau.

## Thông số cơ khí

- Khối lượng toàn xe: 4,6 kg.
- Bánh Mecanum: đường kính 80 mm, bán kính 40 mm.
- JGA25-370 gearbox output: nominal 60 RPM (no-load specification); reduce the
  configured ceiling if loaded wheel tests show the drivetrain cannot sustain it.
- Hộp số của phiên bản 60 RPM: 103:1; PPR danh định encoder trục motor: 11.
- CPR mặc định trong cấu hình đang rà soát: `1048.4/1076.1/1096/1048` count/vòng
  FL/FR/RL/RR. Backup cả `config/robot.yaml` và
  `~/.config/mecanum_robot/encoder_calibration.json`; đừng thay bằng PPR × tỷ số truyền.
- DXF: tấm khung 260 × 360 mm.
- Khoảng cách tâm cụm gá motor trước–sau trong DXF: 237,958 mm, dùng làm wheelbase ban đầu.
- Tâm bánh theo CAD: FL/FR ở `x=+119,000 mm`, RL/RR ở `x=-118,958 mm` theo trục tiến ROS; hai phía ở `y=±104,7785 mm`.
- Wheelbase dùng cho động học là 237,958 mm; track width tâm bánh là 209,557 mm.
- Encoder CPR hiện được nạp từ cấu hình người dùng hoặc `robot.yaml`, theo thứ tự
  FL/FR/RL/RR; giá trị mặc định source là `1048.4/1076.1/1096/1048`. Giá trị đã
  hiệu chuẩn lưu trong `~/.config/mecanum_robot/` được ưu tiên, nên backup thư mục đó.
- Giao diện giới hạn PWM vận hành ở 100–200 cho JGA25-370 60 RPM: manual mặc định
  120, auto 130, lùi thoát đường cụt 115. Firmware vẫn giữ biên tuyệt đối 255 cho
  bộ điều khiển PID; không xem 255 là tốc độ vận hành mặc định.
- Khối "Động học nghịch Mecanum" trên tab điều khiển nhận trực tiếp `vx` (tiến),
`vy` (trái) và `wz` (quay trái), hiển thị trước RPM FL/FR/RL/RR và phát `/cmd_vel_teleop`
  liên tục trong lúc giữ nút chạy. RPM được co đồng đều về giới hạn 60 RPM.

## Quy ước động học

ROS dùng `+x` tiến, `+y` trái và `+theta` quay ngược chiều kim đồng hồ. Với
`L = wheelbase/2 + track_width/2`, động học nghịch là:

```text
[wFL]   1/r [ 1 -1 -L ] [vx]
[wFR] = 1/r [ 1  1  L ] [vy]
[wRL]   1/r [ 1  1 -L ] [wz]
[wRR]   1/r [ 1 -1  L ]
```

Công thức này được chạy trên laptop cho cả chế độ tay và tự hành. App phát vận tốc thân
`(vx, vy, wz)`, controller giới hạn đồng tỷ lệ ở 60 rpm rồi gửi bốn đích
`FL/FR/RL/RR` bằng lệnh `WHEELRPM`; STM32 chỉ đóng vòng PID/thực thi thời gian thực.
Động học thuận từ tick encoder tạo `/odom_raw`; robot_localization EKF nhận vx/vy
cùng tốc độ quay gyro và xuất `/odom` + TF `odom → base_footprint`.
Wheel yaw trong `/odom_raw` không được EKF sử dụng. SLAM Toolbox hiệu chỉnh `map → odom`.

Khi chạy app, launch state estimation khởi tạo Madgwick (`use_mag=false`) và
robot_localization. Cài dependency bằng `./scripts/install_dependencies.sh`; hai package
ROS cần thiết là `ros-humble-imu-tools` và `ros-humble-robot-localization`.

Khi chạy app, RViz mở bản đồ 2D dùng cấu hình `rviz/mecanum_mapping.rviz`.
Cửa sổ robot phần cứng 3D (`rviz/mecanum_robot_3d.rviz`) mở riêng từ nút dashboard.
`/joint_states` đến từ encoder, `/odom` và TF do EKF
phát dựa trên encoder + IMU; dự án không cần Gazebo.

Chạy toàn bộ giao diện bằng đúng một file ở thư mục gốc:

```bash
cd /home/minhquan/DoAn_XeTuHanh_ROS2
python3 app.py
```

Đóng app điều khiển sẽ dừng launch tree và RViz 2D/3D thuộc stack đó. EKF khởi tạo
heading `theta = 90°` trong `odom` (mũi xe hướng +Y của odom).
Controller chỉ phát `/odom_raw` từ encoder ticks; `robot_localization` là node duy nhất
phát `/odom` và TF `odom → base_footprint`. Madgwick chạy `use_mag=false`; pipeline
hiện không dùng từ kế nên yaw không phải heading tuyệt đối. EKF nhận gyro yaw rate;
SLAM hoặc AMCL cung cấp hiệu chỉnh `map → odom`.

## Hiển thị realtime trên bản đồ 2D/3D

Robot di chuyển thật trên cả hai cửa sổ RViz, không bị "ghim" giữa màn hình:

- **3D** (`rviz/mecanum_robot_3d.rviz`): `Fixed Frame = odom`, camera Orbit cũng
  neo ở `odom`, nên robot trôi qua lưới/map. Bản đồ SLAM dùng MarkerArray
  `/map/visual_markers`, mỗi cập nhật thay thế đúng snapshot map trước; LaserScan
  `/scan/local` hiển thị riêng để quan sát robot trên bản đồ.
- **2D** (`rviz/mecanum_mapping.rviz`): khung TopDownOrtho neo ở `odom`
  (trước đây neo `base_footprint` nên robot đứng yên giữa khung, bản đồ trôi).

SLAM Humble dùng `transform_timeout: 0.2 s`. Cấu hình cũ `1.5 s` làm timestamp
TF `map→odom` đi trước đồng hồ laptop khoảng 1,2 s, trong khi scan và TF odom
vẫn cập nhật bình thường; điều này có thể làm vị trí robot hiển thị lệch và gây
extrapolation. Thay đổi được nạp khi bật lại SLAM. Khi bắt đầu SLAM, dashboard
cũng xóa snapshot costmap Nav2 cũ khỏi RViz; heartbeat costmap tự dừng và phát
snapshot rỗng nếu nguồn không cập nhật quá 2,5 s, tránh lớp costmap cũ phủ lên
map SLAM sau khi Nav2 dừng.

## Chống "quay bánh tại chỗ" (motion guard)

Vấn đề: khi kê xe hoặc bánh trượt mất ma sát, encoder vẫn báo bánh đang quay
nên `/odom_raw` báo robot đang chạy, khiến pose trên bản đồ trôi dù thân xe
đứng yên.

Giải pháp (`mecanum_robot/motion_validator.py`, gọi từ `controller`): so khớp
vận tốc encoder với **IMU đã lọc Madgwick** (`/imu/data`) — nguồn quan sát thân xe
độc lập. Khi bánh báo chuyển động mà thân xe **thực sự tĩnh** (không gia tốc động,
không yaw rate) trong suốt `motion_guard_debounce_s`, controller đặt vận tốc gửi
EKF về 0 để pose giữ nguyên; `/joint_states` vẫn cho bánh quay nên vẫn thấy bánh
quay tại chỗ.

- Chỉ áp dụng khi **MANUAL** (`motion_guard_manual_only: true`) để không nhiễu
  Nav2/tự hành.
- Cờ trạng thái hiện trên tab IMU của dashboard: **ĐANG DI CHUYỂN THẬT** /
  **ĐỨNG YÊN** / **TRƯỢT/KÊ BÁNH — ĐÃ CHẶN ODOM**, kèm checkbox bật/tắt.
- Ngưỡng chỉnh trong `config/robot.yaml` (`motion_guard_*`).

> Lưu ý vật lý: gia tốc kế **không** phân biệt được chuyển động đều với thân xe
> đứng yên, nên bộ lọc dựa vào rung động/độ trôi thực tế của thân xe khi chạy trên
> mặt đất. Đây là cơ chế thận trọng, chỉ bật ở chế độ lái tay và tắt được bất cứ lúc nào.

EKF (`config/ekf.yaml`) hợp nhất vận tốc `vx/vy` và yaw rate từ encoder với gyro Z
đã hiệu chuẩn/lọc từ ICM-20948. Pose yaw tích phân trực tiếp trong `/odom_raw` không
được fuse; gyro giúp phản hồi quay nhanh, còn encoder yaw rate giúp hạn chế trôi bias
dài hạn. Bộ lọc không dùng từ kế làm heading tuyệt đối, nên SLAM hoặc AMCL vẫn phải
hiệu chỉnh `map → odom`. Gia tốc thô không fuse vào EKF vì hiệu chuẩn gia tốc hiện chỉ
bù scale theo độ lớn trọng lực, chưa hiệu chuẩn offset từng trục; gia tốc chỉ hỗ trợ
motion guard.

## An toàn trước khi chạy

1. Nâng cả bốn bánh khỏi mặt đất.
2. Flash đúng ESP32 V4 và STM32 V3 nêu ở mục trên.
3. Xác nhận `ENCDIR` để RPM dương khi từng bánh chạy tiến.
4. Giữ PID tắt và thử ở tốc độ thấp khi bốn bánh đang được kê khỏi mặt đất.
5. Chỉ thay wheelbase/track width trong tab Thông số nếu số đo tâm bánh thực tế khác CAD.
6. Chỉ bật PID sau khi chiều và RPM cả bốn encoder đúng.
7. Nút dừng khẩn vật lý vẫn bắt buộc; watchdog phần mềm không thay thế E-stop.

Ngưỡng mặc định cảm biến trước: bắt đầu phanh dưới 45 cm, dừng hẳn ở 25 cm.
Dashboard cho phép chỉnh riêng brake/stop của cả bốn cảm biến và từ chối cấu hình
`brake <= stop`.

## Chỉnh PID: toàn xe và từng bánh

Tab **PID, PWM & Cảm biến** có hai nhóm PID gửi thẳng xuống STM32:

- **PID tốc độ chung cho toàn xe** — một bộ `Kp/Ki/Kd` + `Trim PWM chung`, áp dụng
  đều cho cả bốn bánh qua lệnh `PID,kp,ki,kd` và `TRIM,...`. Nút **Áp dụng PID toàn xe**
  cũng gửi `CCC` và `PIDEN`.
- **PID riêng cho từng bánh (STM32 PIDW)** — mỗi bánh FL/FR/RL/RR có Kp/Ki/Kd riêng.
  Bấm **Lưu PID từng bánh (PIDW)** để gửi `PIDW,FL|FR|RL|RR,kp,ki,kd`. Bấm
  **Đọc lại từ STM32 (GETCFG)** để nạp lại giá trị hiện hành của firmware.

Các ô PID từng bánh tự hiển thị theo telemetry `pid_kp`/`pid_ki`/`pid_kd` của STM32
cho tới khi bạn tự sửa một ô; sau khi sửa, dashboard ngừng ghi đè để không mất giá trị
bạn đang nhập. Bấm **Đọc lại từ STM32 (GETCFG)** nếu muốn đồng bộ lại từ firmware.

Trong chế độ **ĐIỀU KHIỂN**, có thể giữ các phím mũi tên để di chuyển. Giữ đồng
thời hai phím, ví dụ `↑` + `→`, để đi chéo 45°. Thả hết phím sẽ gửi lệnh dừng ngay.

## Ba vòng hiệu chỉnh tự động (bánh nhanh/chậm, đi lệch hướng)

Mecanum rất nhạy với chênh lệch tốc độ giữa bốn bánh: chỉ lệch vài phần trăm là
xe đã đi lệch hướng, đi ngang bị trôi chéo, còn lệnh quay tại chỗ thì biến thành
vừa quay vừa đi ngang. Dự án xử lý bằng ba cơ chế, xem code trong
`mecanum_robot/drive_correction.py` + `hardware_bridge.py`:

1. **Feedback encoder cục bộ trên Pi (`RPM4` relay)** — vòng PID/CCC 50 Hz của
   STM32 trước đây nhận `measuredRPM` sau một vòng lặp Wi-Fi qua laptop
   (~50–100 ms trễ + jitter) nên PID chạy trên dữ liệu cũ → mỗi bánh một tốc độ.
   Giờ `hardware_bridge.py` đọc `rpm` ngay từ frame ESP32 và ghi `RPM4` thẳng
   xuống STM32 (~2 ms, không qua Wi-Fi), đúng như relay `SAFETY` vốn có.
   polarity encoder do laptop học rồi đẩy sang Pi qua `/robot/bridge/pi/tx`
   (`ENCPOL4`). Laptop chỉ giữ đường Wi-Fi làm fallback nếu Pi chưa hỗ trợ
   (kiểm tra field `rpm_feedback_relay` trong `/robot/gateway/status`).
2. **Tự bật PID/CCC sau khi khóa đủ chiều encoder** — CCC (cross-coupling,
   `ccc_gain` mặc định 0.20) cân bằng sai số tốc độ *tương đối* giữa các bánh,
   nhưng chỉ chạy khi `PIDEN=1` và feedback còn mới. Controller tự gửi `PIDEN,1`
   ngay khi cả bốn chiều encoder được học xong (điều kiện an toàn đã thỏa),
   không cần bấm checkbox tay. PID gains để nguyên theo người dùng đặt (gains=0
   thì chỉ CCC làm việc). Tắt bằng tham số `auto_pid_on_polarity_lock:=false`.
   Khi STM32/Pi khởi động lại, controller tự đồng bộ lại trim + PID.
3. **Heading-hold bằng yaw IMU** — trong các lệnh đi thẳng/ngang/chéo (không
   lệnh quay), controller nắm yaw hiện tại làm mục tiêu và cộng một `wz` bù nhỏ
   vào lệnh bánh mỗi khi yaw lệch (giống PX4 MecanumRateControl). Đây là thứ
   giữ đường đi thẳng/thẳng ngang dù roller trượt và bánh lệch nhau. Thả tay,
   lệnh quay, hoặc IMU cũ >0.4 s là nhả hold ngay (người điều khiển luôn làm
   chủ wz). Bật/tắt: `heading_hold_enabled`, gains: `heading_hold_kp/ki/kd`,
   giới hạn bù: `heading_hold_max_wz` (rad/s), deadband: `heading_hold_deadband_deg`.

### Tự calibration trim từ encoder (`WheelTrimLearner`)

Khi cả bốn bánh được lệnh **cùng một độ lớn tốc độ** (đi thẳng, đi ngang, quay
tại chỗ — đúng ba trường hợp mà mecanum đòi hỏi bánh phải khớp nhau) mà một
bánh liên tục lệch trên **5%** so với trung bình các bánh kia trong ≥0.75 s, controller
tăng/giảm PWM trim của bánh đó 1 đơn vị / 0.5 s (giới hạn ±60) và **lưu vào**
`~/.config/mecanum_robot/wheel_trim.json`. Lệnh đi chéo (magnitude các bánh khác
nhau cố ý) và lỗi common-mode (cả bốn bánh cùng chậm — việc của CCC/PID) không
được học. Điều kiện học: chiều encoder đã khóa + xe không ở trạng thái trượt/kê
bánh. Xem giá trị hiện hành ở tab PID → "Vòng hiệu chỉnh tự động"; bấm **Xóa
trim tự học (TRIM_RESET)** để về 0.

## Bản đồ, định vị và điều hướng (tab "Bản đồ & Điều hướng")

Toàn bộ quy trình SLAM → lưu bản đồ → định vị AMCL → tay cầm → Nav2 được điều khiển
từ tab **Bản đồ & Điều hướng** trong dashboard. Các launch liên quan:

| Mục đích | Launch | Ghi chú |
| --- | --- | --- |
| Dựng bản đồ | `slam.launch.py` | SLAM Toolbox (`async`), phát `map → odom` |
| Định vị trên bản đồ đã lưu | `localization.launch.py` | `map_server` + AMCL `OmniMotionModel` |
| Điều hướng tự hành | `navigation.launch.py` | Nav2: planner + controller DWB holonomic |
| `joy_node` trên laptop | `joy_laptop.launch.py` | Khi ghép tay cầm trực tiếp với laptop |

> **Quan trọng:** SLAM Toolbox và AMCL cùng phát `map → odom`. Dashboard tự dừng cái
> này trước khi bật cái kia, nên không bao giờ chạy đồng thời.

### 1. Dựng bản đồ và lưu

1. Mở dashboard, sang tab **Bản đồ & Điều hướng**, đặt **tên bản đồ** (mặc định
   `mecanum_map`) rồi bấm **Bắt đầu lập bản đồ (SLAM)**.
2. Chạy robot bằng tay cầm (mục dưới) hoặc bàn phím để quét toàn bộ khu vực.
3. Bấm **LƯU BẢN ĐỒ hiện tại**. Bản gốc SLAM được ghi vào
   `~/maps/<tên>.yaml|.pgm` (dùng `map_saver_cli`); dashboard tạo thêm
   `~/maps/<tên>_normalized.yaml|.pgm` với biên occupancy được vector hóa rồi
   raster hóa ở độ phân giải cao hơn. Bản gốc không bị ghi đè.
4. Bấm **Dừng SLAM** trước khi chuyển sang định vị.

#### Chỉnh map bằng Pre-Navigation Map Editor (ADR-093/094/095/096)

Tab **SLAM && Nav2** đã bị bỏ. Trong tab **Bản đồ & Điều hướng**, nhóm SAS giữ
combo **Map ~/maps**, **Tải lại**, **Mở SAS với map này** và **Chọn làm AMCL/Nav2**;
tốc độ/PWM Nav2 vẫn được nạp từ `robot.yaml` lúc khởi động dashboard.

1. Sau khi lưu SLAM (hoặc bấm **SAVE ALL** trong editor), bấm **Tải lại**: cả map
   SLAM lẫn thư mục `<tên>_pre_nav_<timestamp>/map.yaml` đều xuất hiện trong combo.
2. **Mở SAS với map này** khởi động server tĩnh nội bộ `127.0.0.1:8765` (tự đổi
   port nếu bận, tự tắt khi đóng app) và truyền `?load=<đường dẫn ~/maps>`. SAS
   cũng có panel **MAP TRONG ~/maps** để chọn map qua API localhost; không còn hộp
   thoại thư mục Windows. Editor vẫn offline, không CDN/npm/build, giữ nguyên 10
   primitive/4 kênh/undo/project/export của upstream và thêm 6 preview, 7 op làm
   sạch, Costmap Settings, Virtual Editor và **SAVE ALL** 8 artifact.
3. **Virtual zone mặc định là đường viền (outline)** — checkbox *Tô kín vùng (No-Entry)*
   mặc định tắt; polygon/rectangle mới vẽ viền cost 254/253/200/50 kèm `THICKNESS`,
   không tô kín. Bật checkbox mới tạo vùng cấm No-Entry tô đầy.
4. **Static Cleaning có tác dụng thật:** 7 op gửi đúng tham số Python; no-op
   `remove_specks` trả byte-identical giữ unknown gốc (ví dụ 147); preview
   `edited` dùng `grayClass()` theo threshold thật; guardrail chặn vẫn hiển thị
   candidate + diff đỏ/xanh/amber/cyan + lý do; nút override **tính lại** candidate
   trong ROI (yêu cầu `no_guard` + ROI + xác nhận), không dùng lại candidate
   full-map đã bị chặn.
5. Nút **Hiện costmap / Ẩn costmap** đổi màu preview; Save All tự bật `combined`
   và có nút **Tải lại map vừa lưu** để soi artifact thật. Không tự normalize map
   nhập, không tự bật AMCL/Nav2. Nếu có vùng keep-out, cặp file được giữ cạnh map
   nhưng Nav2 chưa cấu hình `KeepoutFilter`; muốn dùng cần ADR riêng.
6. **Palette preview đã chốt (ADR-096):** xem đặc tả đầy đủ tại
   [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](docs/SAS_COSTMAP_PREVIEW_SPEC.md).
   Static dùng `0 #FEFEFE`, `1..252` lerp `#EEDCE8→#D8B0C8`, `253 #C8F0F0`,
   `254 #380C44`, `255 #B0B0A8`; virtual band 3 lớp `#78F0F0/#E050E8/#7048B8`,
   fill no-entry 36 %. Band chỉ là hiển thị — cost plugin virtual vẫn là 254.
   Không thay bằng LUT RViz; nếu cố ý đổi màu/band phải cập nhật spec, test,
   `SASPalette.VERSION` và `SHA256SUMS`.
7. **UI Industrial:** dark chrome + canvas sáng, accent cyan/amber, heading sans.
   Inspector tab hoá **Vẽ / Vùng ảo / Làm sạch / Costmap / Lưu / Help**; canvas có
   HUD `LOCAL PREVIEW`, legend costmap/diff, z-index tách map/mask/preview/overlay.
8. Muốn dùng map mới: dừng AMCL/Nav2, chọn map trong combo (nút **Chọn làm
   AMCL/Nav2**), bật lại và kiểm tra `/map` + RViz.

> Map gốc trong `~/maps` chỉ bị đọc, hash không đổi. Không ssh/deploy Pi, không
> gửi goal/`cmd_vel` từ luồng chỉnh map.

> **Tuỳ chọn ADR-079/080 (mặc định TẮT):** khởi động bằng `--slam-voxel` để node fusion phát
> `/slam/voxel_projected_map` (OccupancyGrid latched) và `/slam/voxel_projected_cloud`
> (PointCloud2 `base_link`, tâm voxel có chiều cao thật). Tick checkbox “Gộp vật cản 3D…” rồi Lưu
> ⇒ thêm `<tên>_voxel.yaml/.pgm` (sau đó normalize). Thêm `--voxel-global` để Nav2 dùng cloud này
> ở global costmap theo thứ tự **Static → Voxel → Inflation**; inflation luôn cuối. Cloud là dữ liệu
> đã đối chiếu LiDAR + camera, đã loại người; không đưa `/camera/points_3d` raw vào global.
> Không có flag ⇒ mọi thứ giữ nguyên, không tự nạp map mới vào AMCL/Nav2.

### 2. Định vị bằng AMCL (tự bật cùng Nav2 — ADR-140)

1. Chọn bản đồ ở mục **2) NAV2** rồi bấm **Bật Nav2 (tự bật AMCL)** — dashboard chạy
   `localization.launch.py` với YAML đó (đổi map ⇒ nạp lại AMCL), chờ AMCL có scan rồi bật Nav2.
   **Tắt Nav2 + AMCL** dừng cả hai. Không còn nút AMCL riêng.
2. Đặt vị trí/tư thế đầu bằng nút **Đặt vị trí đầu (AMCL)** trên dashboard hoặc công cụ
   **2D Pose Estimate** trong RViz (đều gửi `/initialpose`).
3. Chờ đám hạt hội tụ quanh robot. `/amcl_pose` và `/particle_cloud` xác nhận đã khóa vị trí.

   > **ADR-088/090:** lifecycle manager được trì hoãn 3 s để discovery ổn định. Nếu response
   > `change_state` vẫn trễ qua Discovery Server, dashboard tự poll/retry transition trong
   > tối đa 18 s và log `[ADR-088]` ra terminal. ADR-090 gọi `GetState`/`ChangeState` trực tiếp
   > bằng client rclpy có sẵn của dashboard (gồm `collision_monitor`); CLI
   > `ros2 lifecycle --no-daemon --spin-time 2` chỉ là lớp cuối khi client chưa thấy service.
   > Fallback không restart tiến trình, không gửi goal/`cmd_vel`; Nav2 dùng cơ chế tương tự
   > ở 6 s/15 s sau khi bật Nav2.

### 3. Điều khiển bằng tay cầm DualShock 4

Tay cầm Sony **CUH-ZCT2G** hiện trên Linux với tên **"Wireless Controller"**. Có thể
ghép Bluetooth qua **Raspberry Pi** hoặc **laptop**, chọn ngay trong dashboard:

1. Trong nhóm **Tay cầm**, chọn **Kết nối Bluetooth qua**: *Raspberry Pi* hoặc *Laptop*.
2. Đưa tay cầm vào chế độ ghép (giữ **PS + Share** tới khi đèn nháy nhanh).
3. Bấm **Kết nối Bluetooth + bật joy**. Dashboard sẽ chạy tuần tự `bluetoothctl`
   (power on → scan → pair → trust → connect) trên máy đã chọn rồi bật `joy_node`.
4. Chọn **ĐIỀU KHIỂN (MANUAL)** trên dashboard, sau đó giữ **L1** và đẩy cần.
   L1 là deadman; chỉ kết nối tay cầm hoặc chọn MANUAL thì robot chưa di chuyển.

Ánh xạ điều khiển:

| Input | Hành động |
| --- | --- |
| Cần trái (analog) | `vx`/`vy` — 8 hướng (tiến/lùi/ngang/chéo 45°) |
| Cần phải X | `wz` — xoay tại chỗ |
| **L1** (giữ) | Deadman — phải giữ mới phát `/cmd_vel_teleop` |
| **R1** (giữ) | Turbo — nhân 1.6× tốc độ |

Ghi chú ghép Bluetooth:

- Pi: đảm bảo user (mặc định `quan`) có quyền dùng `bluetoothctl` (thuộc nhóm
  `bluetooth`, hoặc dịch vụ BlueZ đang bật). Dashboard tự chạy lại gateway để
  container nhận `/dev/input/js*` mới xuất hiện.
- `joy_node` đặt `respawn=True`, nên tự mở thiết bị ngay khi tay cầm được ghép,
  không cần khởi động lại thủ công.
- Có thể đổi host Pi bằng biến môi trường `MECANUM_PI_HOST` (mặc định
  `quan@192.168.137.67`) và workspace bằng `MECANUM_PI_WORKSPACE`.

#### Tay cầm ghép trên Windows, đọc từ WSL2 — "cầu UDP"

WSL2 là **máy ảo**: nó không thấy Bluetooth của Windows, không có `bluetoothctl`
và không có `/dev/input/js*`. Nên tay cầm đã ghép trên Windows **không thể** đọc
trực tiếp trong Ubuntu/WSL. Dự án có sẵn một đường hầm phần mềm:

    Windows (winmm/DirectInput) --UDP/JSON--> joy_udp_bridge --/joy--> gamepad_driver

1. Trên Windows ghép DualShock 4 như bình thường (Settings → Bluetooth & devices).
2. Trong dashboard chọn **Laptop Ubuntu**, bấm **“Tay cầm Windows → WSL2 (cầu UDP)”**
   (hoặc bấm **Kết nối Bluetooth + bật joy** — dashboard tự nhận biết WSL2). Dashboard sẽ:
   - chạy `joy_udp.launch.py` (node `joy_udp_bridge` lắng nghe UDP cổng **9978**),
   - tự chạy `tools/windows/joy_win_sender.py` bên Windows qua WSL interop.
3. Nếu bước tự chạy không thành công, mở Command Prompt/PowerShell trên Windows:

   ```
   py \\wsl.localhost\Ubuntu-22.04\home\<user>\DoAn_XeTuHanh_ROS2\tools\windows\joy_win_sender.py
   ```

   hoặc nháy đúp `run_joy_sender.bat` trong cùng thư mục. Node tự nhận và phát `/joy`
   (~50 Hz) ngay khi có dữ liệu.

Kiểm tra nhanh:

```
# Trong WSL2:
ros2 launch mecanum_robot joy_udp.launch.py
ros2 topic hz /joy

# Trên Windows:
py tools\windows\joy_win_sender.py --list      # liệt kê tay cầm (winmm/DirectInput)
py tools\windows\joy_win_sender.py --monitor   # xem trực tiếp trục/nút để kiểm tra ánh xạ
```

Ghi chú:

- Chương trình Windows chỉ dùng `ctypes` + `winmm` nên **không cần cài thêm gì**.
- `joy_win_sender.py` gửi tới cả `127.0.0.1` lẫn IP của WSL, hợp với cả chế độ mạng
  NAT lẫn mirrored; đổi cổng bằng `--port` (node có tham số `port` tương ứng).
- Node tự ngừng phát khi mất dữ liệu quá 0.5 s, nhờ đó `gamepad_driver` dừng robot
  thay vì giữ lệnh cũ.
- Trục/nút được chuẩn hoá về **đúng thứ tự Linux** (`hid-playstation`), nên
  `config/gamepad.yaml` dùng nguyên vẹn: L1 = deadman, R1 = turbo, cần trái 8 hướng,
  cần phải X xoay.
- Nếu `/joy` có trục thay đổi nhưng robot không chạy, xem `/robot/gamepad/status`:
  cần có `enabled=true`, `connected=true`, `deadman=true`, `state=active`; kiểm tra
  nút L1 bằng `py tools\\windows\\joy_win_sender.py --monitor`. Không bỏ deadman để
  chữa lỗi ánh xạ tay cầm.
- Windows/WinMM có thể báo L1 ở bit khác nhau tùy driver. Dashboard có ô **Bit WinMM
  của L1** (mặc định 4). Khi giữ riêng L1, xem log `joy_udp_bridge` ở terminal app:
  `WinMM buttons=[...]`. Chọn bit xuất hiện khi nhấn L1, bấm **Áp dụng ánh xạ L1**,
  rồi xác nhận log báo `L1 nhận=có`. Cầu UDP ánh xạ bit đó vào Linux button 4; deadman
  vẫn bắt buộc.
- Dashboard báo riêng trạng thái `deadman`, nút Linux được nhận, lệnh vận tốc, và mode
  thực tế của `robot_controller`. Log controller phân biệt lệnh MANUAL bị từ chối do
  sai mode với lệnh đã nhận cùng RPM mục tiêu từng bánh.
- Nếu dashboard đã ở MANUAL nhưng controller/MCU vừa khởi động lại về STOP, bấm
  chọn MANUAL lần nữa sẽ phát lại `MODE,MANUAL` tới hai MCU trước khi bật tay cầm.
  Đây là đồng bộ lại logic đang có, không cần thêm điều khiển nào vào giao diện.
- Tay cầm cắm cáp USB vẫn gắn vào WSL được bằng `usbipd-win` như trước.
- Trên Linux thật hoặc Raspberry Pi, cứ ghép Bluetooth trực tiếp — không cần cầu UDP.

Khi chạy điều khiển từ xa, `app.py` xác nhận cả chiều telemetry Pi → laptop
(`/robot/hardware/status`) và subscriber của Pi trên `/robot/bridge/stm32/tx`.
Nếu một trong hai chiều chưa thấy qua Fast DDS, app dừng trước khi mở điều khiển;
kiểm tra `pi-tunnel status`, Discovery Server `10.200.0.1:11812`, và gateway Pi.

### 4. Điều hướng tự hành (Nav2)

1. Sau khi AMCL đã định vị, bấm **Bật Nav2** (dashboard chạy `navigation.launch.py`).
2. Trong RViz dùng **Nav2 Goal** (công cụ `2D Goal Pose`) để chọn đích.
   Điểm bắt đầu của mũi tên là vị trí đích; hướng mũi tên đặt hướng cuối robot
   cần quay mặt tới. Mũi tên không phải tuyến đường. Tuyến do planner tính được
   hiển thị riêng ở lớp Global Plan/Plan.
3. SmacPlanner2D lập đường tổng thể; Rotation Shim quay robot về hướng đoạn đường
   đầu tiên khi cần, sau đó DWB holonomic bám đường với các mẫu `vx/vy/wz`.
   Nav2 path-following đặt `min_vel_x: 0`, nên không chủ động chạy lùi dọc tuyến;
   robot có thể quay tại chỗ hoặc đi ngang. Behavior `BackUp` vẫn có thể lùi ngắn
   trong bước recovery.
4. Chế độ **NAV** đưa lệnh qua Collision Monitor (`/cmd_vel` → `/cmd_vel_safe`)
   rồi mới xuống STM32; controller chỉ nhận lệnh đã lọc ở NAV. Teleop dùng topic
   riêng `/cmd_vel_teleop`, được chặn theo mode để hai nguồn không cùng lái.
   Dashboard dùng goal đơn lẻ trên bản đồ; bảng tuyến nhiều goal Navigate Through
   Poses đã được gỡ khỏi tab Bản đồ–Điều hướng.

### Kiểm thử chuyển động (Nav2)

Tab **Kiểm thử chuyển động** tự đọc các điểm đã lưu trong
`<map>_destinations.json` của bản đồ chuẩn hóa đang chọn. Sửa cột **Số lần thử**
cho từng điểm A/B/C rồi bấm **BẮT ĐẦU KIỂM THỬ**; mỗi goal dùng
`NavigateToPose` và chạy tuần tự theo vòng. Tab hiển thị:

- số lần thử, số lần hoàn thành, số lần va chạm/dừng do vật cản và tỷ lệ hoàn thành;
- sai số trục X, trục Y, theta và sai số điểm cuối với Mean/Max/Std/Mean abs;
- odom drift, min LiDAR, recoveries, latency;
- biểu đồ để chụp báo cáo và bảng chi tiết từng lần.

Tab không dùng AI/YOLO và không xuất CSV. “Va chạm” ở đây là sự kiện safety-stop
khi LiDAR đồng thời thấy vật cản ≤ 0.35 m trong lúc robot đang chạy; robot không
có bumper nên đây không phải phép đo chạm vật lý. Tab chỉ chạy khi Nav2 action
server và pose AMCL sẵn sàng; rời NAV hoặc bấm DỪNG sẽ hủy goal.

### MIT App Inventor và phân quyền điều khiển

Dashboard có các mode riêng **DỪNG**, **ĐIỀU KHIỂN**, **ĐIỀU KHIỂN MIT**,
**TỰ HÀNH** và **NAV**. Chọn **ĐIỀU KHIỂN MIT** để cấp quyền cho app MIT App
Inventor; chọn **DỪNG** để thu hồi quyền và dừng robot. Hai project `.aia` hiện có
gọi API HTTP cũ `GET /move?dir=...&pwm=...`, joystick dùng
`GET /move?x=...&y=...&pwm=...`, và nút nhả gọi `GET /stop`. Node
`mit_control_server` tương thích API này trên Pi port `8765`, rồi chỉ publish
`/cmd_vel_mit`.

SLAM và AMCL chỉ cung cấp định vị/bản đồ, không chiếm quyền chạy bánh. Hai tác vụ
này khởi động ở STOP; sau khi bật, chọn **ĐIỀU KHIỂN** để lái bằng tay cầm và giữ
deadman L1. Việc bật SLAM/AMCL không tự bật tay cầm hay làm robot chạy.
Khi bật Nav2 từ dashboard, quyền chuyển sang NAV và tay cầm bị disable ngay. Goal
đang hoạt động trong ROS cũng chuyển dashboard sang NAV, kể cả goal được gửi từ
RViz khi Nav2 được khởi chạy ngoài dashboard. Khi Nav2 dừng, mode về STOP; chọn
lại **ĐIỀU KHIỂN** nếu muốn lái tay tiếp.

`laptop_controller` là arbiter duy nhất trước khi lệnh vận tốc thành RPM bánh:

| Mode | Nguồn được chấp nhận | Nguồn bị khóa |
|---|---|---|
| STOP | Không có | Tất cả lệnh chạy |
| MANUAL | Dashboard/tay cầm qua `/cmd_vel_teleop` | MIT, AUTO, Nav2 |
| MIT | MIT App Inventor qua `/cmd_vel_mit` | Dashboard/tay cầm, AUTO, Nav2 |
| AUTO | Tránh vật cản nội bộ | MIT, teleop, Nav2 |
| NAV | Collision Monitor qua `/cmd_vel_safe` | MIT, teleop, AUTO |

Chuyển mode gửi STOP trước khi cấp mode mới, tắt tay cầm nếu rời MANUAL và dừng
Nav2 nếu rời NAV. Kênh MIT giới hạn PWM tối đa 120 ở cả HTTP bridge và controller;
lệnh hết cập nhật sẽ bị watchdog controller đưa về 0. Chọn mode chỉ đổi quyền,
không tự khởi động Nav2 hoặc bật thiết bị khác. Sau khi thêm HTTP bridge, cần
build/deploy gateway Pi để API port 8765 có hiệu lực; source thay đổi trên laptop
riêng lẻ chưa cập nhật image đang chạy trên Pi.

Cấu hình Nav2 nằm ở `config/nav2_params.yaml`; RViz Nav2 dùng `rviz/mecanum_nav2.rviz`
(có sẵn bảng điều khiển Nav2 và công cụ đặt đích). Costmap/AMCL đọc scan từ
`/scan/local` (đã gán lại timestamp theo đồng hồ laptop) để TF khớp giữa hai máy.
PWM Nav2 được giới hạn riêng (120–200), đồng thời cập nhật giới hạn tốc độ DWB và
tốc độ quay Rotation Shim. Với lệnh chuyển động hợp lệ, STM32 bù duty bánh đang
chạy lên ít nhất 120 PWM; bánh có RPM mục tiêu 0 vẫn giữ 0. Controller không nâng
lệnh đã bị Collision Monitor giảm/dừng và dừng Nav2 nếu scan hoặc encoder ESP32
cũ. Costmap mặc định tạo gradient tránh vật cản 0,32 m, giữ scan cục bộ 0,25 s
để giảm nhấp nháy một khung hình. Sketch STM32 cần được nạp lại để bù PWM có hiệu
lực trên mạch; PWM carrier 20 kHz cũng giảm tiếng rít do switching. Xem
`PROJECT_STATE_AND_RECOVERY.md` để biết
những phần đã xác nhận trên thiết bị và những phần chưa thử chuyển động thực tế.


## Map, AMCL và Nav2 hiện tại

Tab SLAM/Nav2 chuẩn hóa occupancy map khi lưu map SLAM và tự tạo map `_normalized` riêng;
bản gốc luôn được giữ. Thuật toán giữ nguyên kích thước vật lý, origin và vùng unknown,
tăng độ phân giải raster tối đa 4 lần và làm mịn contour vật cản (không biến tường thành
đường không có bề dày). AMCL/Nav2 phải dùng cùng YAML đã chuẩn hóa. Dashboard hiển thị
chính map đó; RViz nhận cùng occupancy grid từ map_server và costmap/path từ Nav2.
GUI Route Tool riêng đã bị gỡ ngày 2026-11-30 (ADR-092): không còn console script
`route_tool`, cờ `--route-tool`, nút trong dashboard hay bản nháp cache. Từ 2026-11-30
(ADR-093) công cụ chỉnh map là **SAS Map Editor** — bản web tĩnh đầy đủ công cụ, mở bằng
nút trong tab **Bản đồ & Điều hướng**; YAML/PGM đã export được nút “Nhập map đã chỉnh
sửa” copy thành map mới đã validate. Costmap Studio (ADR-067) vẫn giữ nguyên để xem trước màu/profile
costmap; dashboard và Nav2 dùng chung canvas `dashboard_map.RouteMapView`. Các module
map/costmap dùng chung vẫn phục vụ dashboard và Nav2, không ghi đè `~/maps`.

Tab SLAM/Nav2 cũng có thông số costmap, Smoother và recovery Behaviors. Nav2 dùng SmacPlanner2D,
DWB mecanum, local/global obstacle costmap, SimpleSmoother trong behavior tree và
velocity smoother cho lệnh. Lớp hạt AMCL nằm trong cả hai cấu hình RViz 2D; nếu không
thấy, xác nhận publisher `/particle_cloud`, `/amcl_pose` và scan `/scan/local`. Nút
ẩn costmap chỉ ẩn cloud trong RViz, không tắt costmap mà Nav2 dùng. Chi tiết và các
giới hạn vận hành xem [PROJECT_STATE_AND_RECOVERY.md](PROJECT_STATE_AND_RECOVERY.md).

**Hai bảng màu cố ý tách riêng.** RViz, dashboard và Costmap Studio dùng LUT
ADR-091 trong `mecanum_robot/costmap_palette.py` (xanh tím → xanh dương →
cyan/turquoise → tím magenta trên dải cost 0..255). SAS Pre-Nav browser preview
dùng bảng riêng đã chốt tại
[`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](docs/SAS_COSTMAP_PREVIEW_SPEC.md)
(free gần trắng, inflation hồng, inscribed cyan nhạt, lethal tím đậm, virtual band
3 lớp). Không copy bảng SAS vào `costmap_palette.py` hoặc ngược lại. Rainbow quanh
robot là scan LiDAR theo intensity, không phải costmap. Khởi động lại `app.py` và
RViz để nạp palette.
=======
# JustStarbon112-ROS2_Robot
