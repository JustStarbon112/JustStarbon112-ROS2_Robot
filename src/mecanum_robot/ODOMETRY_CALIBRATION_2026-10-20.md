# Kết quả hiệu chuẩn odometry — robot 4 bánh mecanum

> **Báo cáo đo lịch sử 2026-10-20.** Các số đo không tự cập nhật theo cấu hình
> hiện tại. Nguồn chuẩn hôm nay là `config/robot.yaml`, `config/ekf.yaml` và mã
> `laptop_controller.py`; đặc biệt ICM-20948 đã thay cho mô tả MPU6050 trong báo cáo.
> Xem [`docs/PROJECT_STATE_AND_RECOVERY.md`](../../docs/PROJECT_STATE_AND_RECOVERY.md).

Ngày: 2026-10-20
Điều kiện đo: robot **treo lên cao** (bánh quay tự do, không trượt, không va chạm).
Phương pháp: chuỗi thời gian telemetry ESP32 (`encoder_count`) + đối chiếu `/odom_raw` và `/odom`.

## 1. Cấu trúc topic odometry (đã kiểm chứng trên robot thật)

| Vai trò | Topic thực tế | Ghi chú |
|---|---|---|
| Odometry thô từ encoder (input EKF) | `/odom_raw` | `odom0:` trong `config/ekf.yaml` |
| Input IMU cho EKF | `/imu/data` | `imu_filter_madgwick`, `imu0:` |
| Output EKF (đã hợp nhất) | `/odom` | remap từ `odometry/filtered` trong `state_estimation.launch.py` |
| TF `odom` → `base_footprint` | do `ekf_filter_node` publish | `publish_tf: true` |

Tên topic khác với mô tả trong đề bài (`/wheel_odom_raw`, `/odometry/filtered`) nhưng
**vai trò hoàn toàn đúng**; workspace đã có quy ước riêng nên giữ nguyên.

Cấu hình hợp nhất (`config/ekf.yaml`):

- `odom0_config`: chỉ `vx`, `vy` = true; **mọi trường pose và `wz` = false**
  → không hợp nhất trùng thông tin, không để yaw bánh làm nhiễu.
- `imu0_config`: `roll`, `pitch`, `yaw` = true với `imu0_differential: true`
  → Madgwick là nguồn góc quay **duy nhất** (gyro tích phân có drift).

## 2. Kết quả 8 hướng (PWM max 255, robot treo)

| Hướng | Mẫu bánh đo (rpm) | body vx | body vy | wz |
|---|---|---|---|---|
| Tiến | +82.1, +79.8, +83.2, +80.1 | +0.341 | +0.001 | −0.025 |
| Lùi | −81.1, −83.0, −80.5, −82.2 | −0.342 | −0.000 | −0.017 |
| Trái | −80.9, +80.7, +84.3, −82.0 | +0.002 | +0.343 | −0.022 |
| Phải | +83.0, −82.7, −80.8, +81.3 | +0.001 | −0.343 | −0.017 |
| Chéo TL | 0, +82.6, +85.8, 0 | +0.176 | +0.176 | −0.015 |
| Chéo TR | +83.9, 0, 0, +82.2 | +0.174 | −0.174 | −0.008 |
| Chéo BL | −81.7, 0, 0, −83.0 | −0.173 | +0.173 | −0.006 |
| Chéo SR | 0, −84.4, −82.6, 0 | −0.175 | −0.175 | −0.008 |

8/8 hướng đúng mẫu bánh của `body_to_wheel_mps`.
`|wz| ≤ 0.025 rad/s` ở mọi hướng → không có xoay thừa (mecanum cân bằng tốt).
4 bánh chạy đều nhau, lệch nhau ≤ 2 %.

## 3. Lỗi đã sửa trong `laptop_controller.py` (ảnh hưởng trực tiếp vị trí RViz)

### 3.1 Sai số 645 % trong tốc độ odometry — ĐÃ SỬA

Cách tính cũ chia `delta_counts` cho **thời gian nhận frame** (`now - last_odom_time`).
Nhưng telemetry ESP32 về theo cụm (burst) qua Wi-Fi: độ trễ frame đo được
0.2–128 ms, tần số thực 16.7 Hz thay vì 20 Hz, và nhiều frame mang **cùng bộ
counter cũ**. Hệ quả:

- frame trùng counter → `delta = 0`, `dt` nhỏ → tốc độ bằng 0 xen kẽ
- frame nhảy → `delta` lớn, `dt` lớn → tốc độ vọt lên tới 3018 rad/s

Sai số đo được: **std/mean = 645 %** → vị trí RViz lang thang.

Cách sửa: lấy mốc thời gian từ **nhịp làm mới counter của chính encoder**
(`encoder_sample_period_s`) và **bỏ qua frame có counter không đổi**.

### 3.2 Chu kỳ lấy mẫu phải là chu kỳ thật, không phải danh nghĩa — ĐÃ SỬA

`encoder_sample_period_s` mặc định **0.0642 s** (đo được trên robot, không phải
50 ms danh nghĩa). Lý do: vòng `loop()` của ESP32 phục vụ 4 cảm biến siêu âm,
`pulseIn` chờ tới 18 ms mỗi cảm biến, nên nhịp làm mới counter trượt khỏi cổng
50 ms. Dùng chu kỳ thật giữ lại sai số 9 % còn sót.

### 3.3 `joint.velocity` dùng `rpm` của firmware — ĐÃ SỬA

`joint.velocity` lấy từ trường `rpm` mà ESP32 báo, trong khi tốc độ bánh
giờ lấy từ counter (nhất quán với odometry). RViz hiển thị bánh quay đúng
tốc độ thay vì lệch ~13 %.

### Kết quả sau sửa (đo lại trên robot, robot treo)

| | Sai số so với chuẩn từ count |
|---|---|
| Trước sửa | **645 %** |
| Sau sửa `/odom_raw` | **0.90 %** |
| Sau sửa `/odom` (EKF) | **0.14 %** |

## 4. Phát hiện ở firmware (CHƯA sửa — cần thay đổi phần cứng)

Trường `rpm` của ESP32 **thấp hơn tốc độ thật ~13 %**, đo ổn định trên cả 4 bánh:

| Bánh | count → rpm | ESP32 báo | Tỉ lệ |
|---|---|---|---|
| FL | 74.9 | 66.2 | 1.130 |
| FR | 73.4 | 65.2 | 1.127 |
| RL | 75.2 | 66.3 | 1.133 |
| RR | 74.0 | 65.2 | 1.135 |

Đo bằng cửa sổ 24 s (233 frame) và 36 s (595 frame) → tỉ lệ không đổi, nên
**không phải lỗi đo mà là lỗi thật trong firmware**.

Cơ chế khả dĩ: `updateEncoders()` có cổng 50 ms nhưng vòng `loop()` bị chặn
bởi `updateSensors()` (`pulseIn` chờ tới 18 ms), nên `dt` thực tế lớn hơn 50 ms
trong khi `rpm` được tính theo giả định. `encoder_count` và `wheel_deg`
**không bị ảnh hưởng** (tích phân trực tiếp từ counter), nên **odometry ROS 2
không bị lỗi này** — nó chỉ làm sai:
- vòng lặp tốc độ của STM32 (nó đóng vòng quanh `rpm` sai → bánh quay nhanh
  hơn mục tiêu khoảng 13 %),
- hiển thị tốc độ bánh trên dashboard.

Cách khắc phục nếu muốn sửa firmware: dùng `dt` đo được thay vì giả định
50 ms, hoặc tách `updateSensors()` khỏi vòng encoder.

## 5. Thông số giữ nguyên (theo yêu cầu)

- `encoder_cpr`: 1087 / 1086 / 1088 / 1086 — **không đổi** (đo trực tiếp từ
  counter, và telemetry xác nhận firmware dùng đúng bộ CPR này).
- `wheel_diameter_m` 0.080, `wheelbase_m` 0.237958, `track_width_m` 0.209557,
  `max_motor_rpm` 60, `gear_ratio` 103, `encoder_ppr_motor` 11 — **không đổi**.

## 6. Việc còn lại cần đo trên sàn (bước D của đề bài)

Các thông số trên đã được xác nhận bằng encoder. Để chốt **độ chính xác vị trí
tuyệt đối** cần đặt robot xuống sàn và đo bằng thước:

1. Chạy thẳng 2.000 m → so `odom_raw` với khoảng cách thật → hệ số tỉ lệ.
2. Quay đúng 360° (hoặc 90°) → so yaw tích phân với góc thật → kiểm tra
   `wheelbase`/`track_width` và độ trượt ngang của bánh mecanum.
3. Chạy chéo 45° → đo cả 2 thành phần x/y.
4. Lặp lại mỗi phép 3 lần để lấy sai số trung bình.

## 7. Lưu ý vận hành quan trọng

### 7.1 Chỉ mở một bộ não

Các phiên `app.py` / `core.launch.py` còn sống sẽ publish trùng `/odom_raw`,
`/imu/data`, `/odom` → EKF hợp nhất nhiều nguồn, yaw nhảy, pose sai. Controller
tự cảnh báo: *"Phát hiện N publisher trên /odom - nguồn trùng sẽ làm nhiễu
YAW/pose"*. Dùng `restart_clean_stack.sh` để dọn và khởi động một stack sạch.

### 7.2 Mọi lệnh phải đi qua `/robot/command`

`robot_controller` là publisher **duy nhất** của `/robot/bridge/stm32/tx` và
`/robot/bridge/esp32/tx`; publish thẳng vào hai topic đó sẽ không tới thiết bị.
Định dạng: `{"target": "both|esp32|stm32", "command": "..."}`.

### 7.3 `motion_guard` chặn twist khi robot treo

Khi bánh quay mà thân không động (robot treo, bánh trượt), `motion_validator`
cố ý zero twist để pose EKF không tiến → `/odom_raw` twist = 0. Đây là hành vi
đúng và cần giữ. Khi hiệu chuẩn với robot treo, tắt nó tạm bằng
`MOTIONGUARD,0`; khi robot trên sàn, bật lại `MOTIONGUARD,1`.

## 8. Script dùng để lặp lại phép đo

- `scripts/calibrate_encoders.py` — phase 1 (từng bánh, PWM mở) và
  phase 2 (8 hướng, hở vòng bằng `PWM4` hoặc đóng vòng bằng `/cmd_vel`).
- `scripts/test_odometry_8_directions.py` — 8 hướng qua `/cmd_vel` kèm
  giám sát an toàn bằng LiDAR (bỏ qua hướng bị vật cản chặn).
- `scripts/probe_esp_rpm.py` — đọc `GETCFG` và đối chiếu 3 cách đo tốc độ.
- `../../scripts/restart_clean_stack.sh` — dọn các phiên cũ và khởi động 1 stack sạch.
