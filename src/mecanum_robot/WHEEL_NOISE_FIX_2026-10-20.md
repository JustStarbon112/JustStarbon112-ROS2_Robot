# Sửa lỗi nhiễu bánh + hiệu chuẩn chế độ lái ô tô

> Báo cáo sự cố/đo đạc lịch sử ngày 2026-10-20; một số giá trị firmware và Nav2
> trong thân tài liệu có thể đã thay đổi. Cấu hình hiện tại ở `config/robot.yaml`,
> `config/nav2_params.yaml` và source firmware; xem
> [`docs/PROJECT_STATE_AND_RECOVERY.md`](../../docs/PROJECT_STATE_AND_RECOVERY.md) trước khi áp dụng.

Ngày: 2026-10-20 (bổ sung sau buổi hiệu chuẩn odometry)
Điều kiện đo: robot **treo lên cao** (bánh quay tự do, không trượt, không va chạm).

## 1. Triệu chứng bạn báo

> "Bánh trái quay bắt buộc bánh phải dừng, nhưng bánh phải bị nhiễu và tự quay
> nhích 1 ít."

Đo được trước khi sửa:

| Tình huống | Bánh được yêu cầu dừng | Ghi chú |
|---|---|---|
| FL+RL = 60 rpm, FR+RR = 0 | **1.96 / 2.00 rpm** | nhiễu ✓ tái hiện đúng |
| Lái ô tô: ngoài 60 / trong 20 | trong đo **35.3 / 39.2 rpm** | lệch ~2× |

## 2. Nguyên nhân gốc (3 lỗi riêng biệt, đều trong firmware STM32)

### 2.1 Trim áp cả lên bánh đứng yên — `brakeIdle` không chạy

```cpp
if(value>0)value+=pwmTrim[i];else if(value<0)value-=pwmTrim[i];   // cả 4 bánh
output[i]=limitPWM((int)round(value));
setMotors(output[0],output[1],output[2],output[3],!closedLoopActive,true);
```

`setMotors` chỉ gọi `brakeMotor()` (phan dynamic) khi `values[i]==0`. Nhưng trim
đã cộng vào `output[i]` **trước đó**, nên với `trim = [-5,-2,3,4]` bánh đứng yên
nhận PWM = −2 hoặc +4 ≠ 0 → **không được phanh** → bánh được cấp điện → quay
nhiễu, đúng triệu chứng bạn mô tả.

**Sửa:** trim chỉ áp cho bánh thật sự chạy; bánh có `|target| < 1 rpm` bị ép về
đúng 0 nên `brakeIdle` phanh được.

### 2.2 Sai đơn vị trong vòng PID → vòng điều khiển dao động

```cpp
return pid[i].kp*error+pid[i].ki*pid[i].integral+pid[i].kd*derivative;  // trả về RPM
```

Kết quả (RPM) bị cộng thẳng vào giá trị PWM. Với `kp=8` và sai số 40 rpm,
lệnh cộng lên 320 — vượt xa phạm vi PWM.

**Sửa:** quy đổi sang đơn vị PWM (`rpmCorrection / maxMotorRPM * 255`) và giới hạn
±255 PWM.

### 2.3 PID và CCC tranh chấp với nhau

`motorControl()` cộng cả `pidCorrection()` (sửa sai số tổng) và
`cccCorrection[]` (sửa sai số chuẩn hoá) — cả hai đều kéo bánh về target của nó.
Đo được: mục tiêu 20 rpm dao động giữa 9 và 64 rpm.

**Sửa:** CCC chỉ dùng khi **chưa có** gain PID nào (`pidHasGain`), vì khi đó CCC là
cơ chế duy nhất để cân bằng tốc độ giữa các bánh.

### 2.4 (phụ) Vòng điều khiển 50 Hz dùng feedback 20 Hz

Feedback `RPM4` về 20 Hz, vòng lặp chạy 50 Hz → cùng một số đo bị dùng 2–3 lần
liên tiếp → vòng điều khiển săn tìm (hunting).

**Sửa:** khi có gain PID thật, vòng lặp chỉ bước khi **có số đo mới** về.

## 3. Firmware đã nạp lại

| Bước | Nội dung |
|---|---|
| Backup | `dump_image /tmp/stm32_backup.bin 0x8000000 0x10000` (trên Pi, qua ST-Link) |
| Build | `arduino-cli compile --fqbn STMicroelectronics:stm32:GenF1` (laptop) |
| Nạp | `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program ... verify reset exit"` |

Nạp qua ST-Link V2 cắm trên Pi. Backup cũ vẫn ở `/tmp/stm32_backup.bin` trên Pi.

## 4. Hiệu chuẩn PID và trim

Đo bằng `scripts/calibrate_wheel_pid.py` (chạy thẳng 50 rpm; lái ô tô ngoài 60 /
trong 20 rpm). Kết quả chọn:

- **PID gain: `kp=8.0, ki=0, kd=0`** cho cả 4 bánh (`kp` tính theo PWM/RPM)
- **Trim: `[-5, -1, 6, 6]`** (FL/FR/RL/RR)

Với giá trị này, chạy thẳng 50 rpm cho 4 bánh lệch **0.4–1.6 rpm (0.8–3.2 %)**.

### Vì sao bánh trong của cung đường vẫn lệch

Bánh trong bị **kéo bởi con lăn của bánh ngoài**. Tỉ lệ bánh trong/ngoài vẫn
đúng (3:1) nên hình học cung đường giữ được, nhưng **tốc độ thực** của cả hai
phía cùng thấp hơn mục tiêu ~13–16 %. Muốn sửa triệt để cần hiệu chuẩn lại trên
sàn (bánh có tải), không phải khi treo.

## 5. Kết quả sau khi sửa (3 lần lặp, robot treo)

| Tình huống | Bánh idle | Bánh chạy |
|---|---|---|
| FL+RL = 60, FR+RR = 0 | **0.00 / 0.00 rpm** | 81.6 – 86.2 |
| Chéo TL (0, 60, 60, 0) | **0.00 / 0.00 rpm** | 82.3 – 85.6 |
| Lái ô tô (ngoài 60, trong 20) | 49.3 – 53.1 (đang chạy) | 80.6 – 85.3 |

**Hiện tượng nhiễu bánh đã hết**: bánh được yêu cầu dừng giữ **0.00 rpm** ở 3/3
lần lặp, trước khi sửa là 1.96 – 2.00 rpm.

## 6. Cấu hình được lưu và tự nạp

- `mecanum_robot/wheel_pid_store.py` — lưu PID + trim tại
  `~/.config/mecanum_robot/wheel_pid.json`
- `robot_controller` **tự gửi** `PIDW` + `TRIM` mỗi 2 giây trong heartbeat, vì
  STM32 chỉ giữ gain trong RAM và mất khi khởi động lại.
- Lệnh `PIDW,<bánh>,kp,ki,kd` qua `/robot/command` để chỉnh tay (dashboard đã có
  ô nhập, giờ controller nhận và lưu lại).

## 7. Chế độ lái ô tô (cần phải)

Tay cầm giữ nguyên như bạn đã xác nhận: **cần trái = 8 hướng mecanum, cần phải =
lái ô tô**.

Đã thêm chế độ lái ô tô cho cần phải (`car_steering: true` trong
`config/gamepad.yaml`):

- góc lái đặt **bán kính cung đường**, nên tốc độ càng nhanh càng khó rẽ và bán
  kính **không đổi** theo tốc độ (như xe thật),
- đứng yên thì **không xoay tại chỗ** (xe thật cũng vậy),
- lùi thì hướng rẽ đảo (như xe lùi),
- cần trái 8 hướng **không bị ảnh hưởng**.

Tham số: `car_steer_gain: 2.2` (bán kính nhỏ nhất 1/2.2 m khi lái hết cỡ),
`car_min_speed_mps: 0.06`.

### Cái giá của chế độ lái ô tô với mecanum

Bánh trong của cung đường bị con lăn kéo nên **tốc độ thực luôn thấp hơn mục
tiêu** (đo được ~13–16 % khi treo). Tỉ lệ bánh trong/ngoài vẫn đúng nên hình
học cung đường giữ được, nhưng bán kính thực tế rộng hơn lệnh. Muốn bám sát
hơn thì cần hiệu chuẩn lại PID trên **sàn** (bánh có tải), không phải khi treo.

## 8. Lỗi odometry đã sửa ở buổi trước (còn giữ nguyên)

| | Sai số |
|---|---|
| Trước (chia delta count cho thời gian nhận frame) | **645 %** |
| Sau (`encoder_sample_period_s = 0.0642`) | `/odom_raw` **0.90 %**, `/odom` **0.14 %** |

## 8b. Xung đột trim: hai nguồn ghi cùng một thanh ghi STM32

`robot_controller` có hai cơ chế cùng ghi lệnh `TRIM` xuống STM32:

1. **auto-learner** (`learn_wheel_trim`) học trim lúc chạy và lưu vào
   `~/.config/mecanum_robot/wheel_trim.json`,
2. **trim hiệu chuẩn** đi kèm gain PID, lưu trong `wheel_pid.json`.

Cả hai đều ghi mỗi 2 giây qua heartbeat, nên giá trị trên STM32 **nhảy qua lại**
giữa `[-5,-1,6,6]` và `[-7,0,7,7]` → tốc độ đo được dao động.

**Sửa:** trim đi kèm gain PID là bản hiệu chuẩn và được ưu tiên; auto-learner
chỉ học khi **chưa có** trim hiệu chuẩn (`wheel_trim is None`).

## 9. Phát hiện lớn: `motor_polarity` sai → 2 bánh trái chạy NGƯỢC

Khi kiểm tra đủ 4 bánh trong chế độ lái ô tô, đo từng bánh riêng (PWM 200 cho
một bánh, ba bánh còn lại dừng):

| Bánh | `motor_polarity` = [1,1,1,1] | `motor_polarity` = [-1,1,-1,1] |
|---|---|---|
| FL | **−1304 counts/s (ÂM)** | +1268 (DƯƠNG) |
| FR | +1263 (DƯƠNG) | +1275 (DƯƠNG) |
| RL | **−1251 (ÂM)** | +1234 (DƯƠNG) |
| RR | +1262 (DƯƠNG) | +1265 (DƯƠNG) |

**Hai bánh trái gắn motor ngược cực.** Với cấu hình cũ, mỗi lệnh "tiến" làm
robot **tiến 2 bánh và lùi 2 bánh** → robot không đi thẳng được, và vòng tốc độ
còn bị kéo sang dấu âm nên PWM bị đảo (`pwm = [217, -42, -49, -49]` khi lệnh là
`+50` cho cả bốn bánh).

Đã sửa: `~/.config/mecanum_robot/motor_polarity.json` = **`[-1, 1, -1, 1]`**.

Kiểm chứng sau sửa — dấu của cả 4 bánh **ổn định 5/5 lần**:

```
FL: +++++  -> ON DINH
FR: +++++  -> ON DINH
RL: +++++  -> ON DINH
RR: +++++  -> ON DINH
```

### 9b. Bridge trên Pi là bản cũ, thiếu relay RPM4

`robot_controller` chỉ gửi `RPM4` (feedback tốc độ) qua Wi-Fi khi
`pi_relays_rpm` là False. Cờ này được bật khi bridge báo
`rpm_relay == "esp32_to_stm32_local"`, nhưng **bridge trên Pi là bản cũ, không
có trường đó** (thiếu cả `relay_rpm_feedback`, `on_pi_command`, `ENCPOL4`).

Hậu quả: controller gửi `RPM4,0,0,0,0` liên tục xuống STM32, làm `measuredRPM`
bị gán sai → vòng PID tính sai → bánh bị đảo chiều.

Đã đồng bộ toàn bộ package `mecanum_robot` xuống Pi và build lại
(`colcon build --merge-install --symlink-install`). Sau đó:

- `rpm_relay = esp32_to_stm32_local` ✓
- `rpm_feedback_relay = pi_local` ✓
- Controller **không còn** gửi `RPM4` qua Wi-Fi ✓

### 9c. Gain PID mới

`kp=4.0, ki=0.3, kd=0` cho cả 4 bánh (đo bằng `calibrate_wheel_pid.py`; `kp=8`
chạy thẳng 50 rpm lệch 4 % nhưng bánh trong của cung đường dao động 9↔35 rpm).

## 9. Nav2: để robot di chuyển linh hoạt hơn 8 hướng

Vấn đề: Nav2 vốn đã lấy mẫu vận tốc liên tục (`vx_samples: 20`,
`vy_samples: 20` → 400 mẫu), **không** phải chỉ 8 hướng. Nhưng cảm giác "chỉ
đi được 8 hướng" đến từ ba nguyên nhân:

### 9.1 `velocity_smoother` không bao giờ dừng

```yaml
min_velocity: [-0.22, -0.16, -1.0]   # trước
```

Giá trị **âm** của `min_velocity` bảo cho smoother giữ lại vận tốc âm cuối cùng
thay vì dừng → robot trôi sau mỗi lệnh Nav2 và không bao giờ đứng yên. Đã đổi
thành `[0.0, 0.0, 0.0]`; phạm vi lùi vẫn do `max_velocity` + `max_decel` đảm bảo.

### 9.2 Global planner NavFn giả định xe ô tô

NavFn dựng đường trên lưới với giả thiết bán kính vòng quay tối thiểu, nên
robot phải vung rộng mới đi được. Đã chuyển sang **Smac 2D** — nó tìm đường
trong mặt phẳng và **bỏ qua hướng** đầu xe, đúng như mecanum (quay tại chỗ
được, không có bán kính vòng quay tối thiểu).

Lưu ý kỹ thuật: Nav2 humble đọc tham số của plugin theo dạng phẳng
`SmacPlanner2D.plugin` (có dấu chấm), **không** phải khối lồng. Tham số
`motion_model_for_search` thuộc planner hybrid/lattice, Smac 2D không đọc —
đã bỏ. Cũng đã bỏ khối `planner_server` trùng lặp trong file (khối cũ đè lên
khối mới khiến `planner_plugins` vẫn trỏ về `GridBased`).

Đã kiểm chứng: `planner_server` khởi động với file này → **0 warning, 0 lỗi**,
plugin nạp đúng `nav2_smac_planner::SmacPlanner2D`.

### 9.3 Vận tốc vẫn còn thấp

`max_vel_x: 0.22`, `max_vel_y: 0.16` — bám sát giới hạn thật của cơ cấu
(60 rpm × bánh 80 mm = 0.2513 m/s). Muốn nhanh hơn thì phải nâng `max_motor_rpm`
trong `robot.yaml`, nhưng đó là thay đổi thông số phần cứng nên chưa tự ý làm.

## 10. Việc còn lại

- **Hiệu chuẩn lại PID trên sàn** (bánh có tải) để bám sát mục tiêu — hiện đang
  treo nên bánh quay tự do.
- **Đo khoảng cách thật** bằng thước cho: chạy thẳng 2 m, quay đúng 90°/360°,
  chạy chéo 45° → chốt hệ số tỉ lệ vị trí tuyệt đối.
- Bàn giao firmware đã sửa cho file `firmware/STM32_Mecanum_GATEWAY_V3/` (nguồn
  đã cập nhật, cần nạp lại nếu máy khác dùng bản cũ).
