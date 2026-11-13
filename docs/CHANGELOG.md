# CHANGELOG — nhật ký thay đổi & bàn giao giữa các agent

> **Append-only.** Mỗi lần sửa code (kể cả sửa tài liệu) thêm **một** entry mới lên đầu.
> Không sửa/xoá entry cũ. Đây là kênh bàn giao chính giữa Codex và OpenCode.

## Template (copy nguyên khối, điền vào)

```markdown
## YYYY-MM-DD HH:MM · <TênAgent>
**Phase:** <số phase> — <tên việc>
**Đổi:** <file 1> · <file 2> (mới/sửa/xoá)
**Vì sao:** <lý do 1 dòng>
**Test:** <lệnh đã chạy> → <kết quả>
**Kết quả:** ĐẠT / CHƯA ĐẠT <tiêu chí nào>
**Tiếp theo:** <việc kế tiếp cụ thể>
**Rủi ro / chưa làm:** <nếu có>
```

Ghi chú:
- "Đổi" phải liệt kê **đường dẫn thật**, không ghi chung chung.
- Nếu chưa test được, ghi rõ `chưa test` + lý do — **không được bỏ trống**.
- Nếu revert, vẫn thêm entry mới mô tả việc revert.

## 2026-11-14 04:10 · Claude
**Phase:** 2 — Nav2 tốc độ thấp mượt hơn: sàn tốc độ bánh 28.2 → 16 RPM (tham số)
**Đổi:** `src/mecanum_robot/mecanum_robot/control_logic.py` (`nav_low_speed_boost_factor`) ·
`src/mecanum_robot/mecanum_robot/laptop_controller.py` (tham số `nav_min_wheel_rpm`, thay hằng
`120/255·max_motor_rpm`) · `src/mecanum_robot/config/robot.yaml` (`nav_min_wheel_rpm: 16.0`) ·
`src/mecanum_robot/test/test_control_logic.py` (4 test) · `scripts/lowspeed_tracking_2026-11-14.json` ·
`docs/DECISIONS.md` (ADR-016) · `docs/STATUS.md`.
**Vì sao:** người dùng hỏi có cần "PID cho Nav2". Không: Nav2 MPPI đã là bộ điều khiển vòng kín;
HeadingHold ("PID toàn xe") tự tắt ở NAV (đúng). Nhưng controller nhân mọi lệnh Nav2 có bánh < 28.2 RPM
(~0.12 m/s) lên 28.2 RPM — miếng vá cho PID cũ Ki=0 — khiến xe vọt khi MPPI giảm tốc gần đích.
**Test:** đo vòng kín PID mới (kê bánh): 5 RPM → 3/−0.5 RPM (giật, PWM σ 16–50); 8 → 4.6 (−40 %);
12 → 10 (−17 %, σ 7–13); **16 → 15.2–15.5 (−3…−5 %, σ 1–3)**; 20–60 ±2 %. Chọn sàn 16 RPM (~0.067 m/s).
`pytest test/` 243 passed; `colcon build` PASS.
**Kết quả:** ĐẠT code/test. Chưa thử Nav2 trên sàn.
**Tiếp theo:** người dùng chạy Nav2 trên sàn (đích 1.5 m, cua 90°, dừng tại đích); nếu cần chỉnh tiếp
MPPI/velocity_smoother theo số đo — không thêm PID.
**Rủi ro / chưa làm:** dưới 16 RPM vẫn là giới hạn cơ khí của motor; có tải trên sàn ngưỡng có thể khác
(chỉnh `nav_min_wheel_rpm` trong `robot.yaml`, 0 = tắt).

## 2026-11-14 03:40 · Claude
**Phase:** 2 — dọn cấu hình trim cũ
**Đổi:** `~/.config/mecanum_robot/wheel_trim.json` (−5,−1,6,6 → 0,0,0,0; bản cũ `.bak-2026-11-14`) · `docs/STATUS.md`.
**Vì sao:** trim tự học phía laptop đã bị bỏ qua từ khi `wheel_pid.json` có trim hiệu chuẩn (ADR-015);
đặt về 0 để không còn số cũ gây nhầm.
**Test:** `load_wheel_trim()` → (0, 0, 0, 0). Không ảnh hưởng hành vi (controller dùng trim trong `wheel_pid.json`).
**Kết quả:** ĐẠT.
**Tiếp theo:** thử robot trên sàn với PID mới.
**Rủi ro / chưa làm:** không.

## 2026-11-14 03:25 · Claude
**Phase:** 2 — hiệu chuẩn PID/trim 4 bánh: quay đều, bám lệnh ±2 % ở 20–60 RPM, hết chập chờn
**Đổi:** `~/.config/mecanum_robot/wheel_pid.json` (PID mọi bánh `(0.5, 2.0, 0.0)`, trim `[0,0,0,0]`;
bản cũ `wheel_pid.json.bak-2026-11-14`) · `src/mecanum_robot/mecanum_robot/wheel_pid_store.py` (mặc định
cùng giá trị, thay Kp=8 / trim (-5,-1,6,6)) · `scripts/calibrate_mecanum_8_directions.py` (sửa lỗi đơn vị
`derive_trim`) · `scripts/8dir_calibration_2026-11-14.json`, `scripts/pid_sweep_2026-11-14.json`,
`scripts/8dir_report_2026-11-14_tuned.json` (báo cáo mới) · `docs/DECISIONS.md` (ADR-015) ·
`docs/STATUS.md` · `PROJECT_STATE_AND_RECOVERY.md`.
**Vì sao:** bánh chập chờn ở test 8 hướng 02:30. Đo được: (1) PWM 255 vòng hở cả 4 motor ~72 RPM
— motor đủ mạnh; (2) cấu hình cũ Kp 0.7, **Ki 0**, trim −84/−74/−66/−84 cho lệnh 35 RPM chỉ ra
**9–12 RPM (−70 %)**, 55 RPM ra 41–45 RPM; (3) trim âm lớn đẩy PWM lùi tốc độ thấp xuống dưới ngưỡng
khởi động motor → PID săn (lệch 28 %, PWM σ tới 43); (4) `derive_trim` chia sai số m/s cho
`max(reference, 1.0)` → sai số bị thu nhỏ ~7 lần, trim không bao giờ hội tụ; (5) `test_mecanum_8_directions.py`
chạy trong container Pi không có `wheel_pid.json` → ghi đè PID mặc định 1.0/0.1/0.3 giữa mỗi hướng.
**Test:** quét vòng kín 11 cấu hình × 20/35/55 RPM × tiến/lùi (đo encoder ESP32 16 Hz + PWM STM32):
chọn Kp 0.5 / Ki 2.0 / trim 0 → sai số ≤ 1.9 %, lệch giữa bánh ≤ 0.6 %, PWM σ ≤ 3.7 ở mọi điểm.
Kiểm chứng `test_mecanum_8_directions.py --rpm 60 --seconds 20 --pause 5` (chạy trên laptop):
**0 bất thường / 32 phép đo OK**, RPM 59.6–61.6, σ ±1.3–4.3 (trước ±10–24), quãng đường 4 bánh lệch
≤ 1.6 % mọi hướng (trước tới 12.4 %), bánh đứng ở đường chéo 0 xung. `pytest test/` 239 passed.
**Kết quả:** ĐẠT trên robot kê bánh. Giới hạn tốc độ không đổi (motor 72 RPM > trần 60 RPM).
**Tiếp theo:** mở `app.py` (controller tự đẩy `wheel_pid.json` khi khởi động) và thử trên sàn: đi thẳng
2 m, trượt ngang, Nav2 — kiểm tra độ thẳng/odometry khi có tải.
**Rủi ro / chưa làm:** đo khi bánh không tải; trên sàn có ma sát, nên kiểm lại. Muốn chạy test 8 hướng,
chạy trên laptop (không trong container) để dùng đúng PID.

## 2026-11-14 02:30 · Claude
**Phase:** 0 — kiểm tra 4 bánh 8 hướng sau khi đấu lại dây A/B encoder FR
**Đổi:** `scripts/8dir_report_2026-11-14.json` (mới, báo cáo). Không sửa code. RViz 3D mở bằng
node tạm (robot_state_publisher + `/joint_states` từ encoder ESP32 / CPR), Fixed Frame `base_footprint`.
**Vì sao:** người dùng sửa dây encoder FR (trước đó FR đo 0 RPM) và cần số liệu calibration.
**Test:** `scripts/test_mecanum_8_directions.py --seconds 20 --pause 5` trong container Pi, robot kê bánh,
app tắt. Quãng đường = |encoderΔ| / CPR(1048.4/1076.1/1096/1048) · 2π·0.040 m (cửa sổ 19 s/hướng):
forward 4.08/3.97/3.75/3.78 m; reverse 3.77/3.78/**4.46**/3.87; left 3.93/4.00/3.85/3.90;
right 3.97/3.84/**4.50**/3.83; forward_left FR/RL 3.96/3.98; reverse_right FR/RL 3.96/**4.43**;
forward_right FL/RR 3.95/3.89; reverse_left FL/RR 3.87/3.92. Bánh đứng (đường chéo) 0 xung.
Polarity 4 bánh nhất quán 6/6.
**Kết quả:** FR **đã hoạt động** (+17008 xung tiến). 3 bánh FL/FR/RR lệch nhau ≤ ±5 %.
**RL quay lùi đi xa hơn 15.6 %** so với khi quay tiến (4.46 vs 3.86 m) — chỉ RL, cả 3 hướng có RL lùi.
Mọi bánh bão hoà PWM 255 ở ~48–50 RPM (thấp hơn lệnh 60 RPM) nên test đo tốc độ tối đa vòng hở,
không đo PID. 18 cờ "unstable/under-speed" của script đến từ RPM STM32 (telemetry 2 Hz, nhiễu);
encoder ESP32 đều nhất quán. `trim_suggestion` của script (FR +20) dựa trên RPM STM32 nhiễu → chưa áp dụng.
**Tiếp theo:** test lại ở 40 RPM (dưới mức bão hoà) để đánh giá PID cân bánh; kiểm tra cơ khí/motor RL.
**Rủi ro / chưa làm:** chưa ghi trim/tham số nào.

## 2026-11-14 02:00 · Claude
**Phase:** 2 — dọn 12 test lỗi thời + sửa lỗi khởi động/thoát thấy trong log `app.py`
**Đổi:** `src/mecanum_robot/test/test_gamepad.py` · `test_control_logic.py` · `test_kinematics.py` ·
`test_tf_tree.py` (chỉ sửa kỳ vọng) · `src/mecanum_robot/test/test_app_probes.py` (mới, 4 test) ·
`src/mecanum_robot/mecanum_robot/app.py` (probe retry khi timeout; dừng QThread khi Ctrl+C) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` (`stop_background_threads`) ·
`src/mecanum_robot/mecanum_robot/labview_tcp_sender.py` (không shutdown 2 lần) · `docs/STATUS.md` · `AGENTS.md`.
**Vì sao:** người dùng thử tay cầm trên robot (log 2026-11-14 00:50) — hành vi đúng, nên 12 test FAIL
từ baseline là test lỗi thời: (1) dấu trục ngang: DS4 Linux X tăng sang PHẢI, `LX=+1` → `vy=−0.22`
(trượt phải) — test cũ giả định ngược và tự mâu thuẫn; (2) cần trái là vectơ 360° kẹp trong vòng tròn
đơn vị → góc đầy cho `0.22·√0.5` mỗi trục; (3) `gamepad.yaml enabled: false`, dashboard bật khi chọn
MANUAL; (4) đi chéo tiến-phải: FL/RR quay, FR/RL đứng (log `60/-2.9/-2.9/60`); (5) xoay nhân
`YAW_KINEMATIC_SCALE`; (6) URDF giữ `<wheel>_wheel_link` + joint continuous vì controller phát
`/joint_states` cho chúng — kế hoạch `*_wheel_zero_link` chưa từng áp dụng.
Log còn cho thấy: mỗi lần mở app gateway Pi bị khởi động lại ("Khôi phục gateway Pi một lần") do
`pi_hardware_status_visible`/`pi_stm32_command_subscriber_visible` coi `TimeoutExpired` là thất bại
cuối cùng (bỏ các lần thử còn lại); Ctrl+C sinh traceback `rcl_shutdown already called` và
`QThread: Destroyed while thread is still running` → `Aborted`.
**Test:** `pytest test/` → **239 passed, 0 failed** (trước: 223 passed, 12 failed).
`test_app_probes.py` FAIL 3/4 khi tạm bỏ bản sửa app.py, PASS 4/4 khi có. `colcon build` PASS.
**Kết quả:** ĐẠT phần test/code; chưa chạy lại `app.py` để thấy hết dòng "Khôi phục gateway".
**Tiếp theo:** người dùng mở `app.py` xác nhận không còn khởi động lại gateway; Ctrl+C thoát sạch.
**Rủi ro / chưa làm:** **bánh FR luôn đo 0 RPM** trong log (`STM32 measured RPM FL/FR/RL/RR=
44.7/0.0/41.6/44.7` dù PWM FR ±200) — encoder hoặc motor FR; cần kiểm tra phần cứng, không sửa bằng code.

## 2026-11-14 01:20 · Claude
**Phase:** 3 — Claude tự hiệu chuẩn camera↔LiDAR bằng số đo thật; bỏ nút hiệu chuẩn khỏi dashboard
**Đổi:** `src/mecanum_robot/config/camera_intrinsics.yaml`, `camera_lidar_extrinsics.yaml` (giá trị mới) ·
`~/.config/mecanum_robot/camera_{intrinsics,lidar_extrinsics}.yaml` (bản đang dùng, ngoài repo) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` (xoá nhóm "Hiệu chuẩn camera↔LiDAR": nút Chụp/Giải/
Làm lại, thanh trượt Δz/Δpitch, Lưu tinh chỉnh và các handler; giữ checkbox overlay) ·
`src/mecanum_robot/mecanum_robot/camera_lidar_autocal.py` (chú thích YAML extrinsic) ·
`docs/DECISIONS.md` (ADR-014) · `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `README.md` · `AGENTS.md`.
**Vì sao:** người dùng không muốn tự thao tác; cung cấp số đo: tấm xốp trắng cách ống kính
**28 cm**, mép sau camera cách LiDAR **3 cm**, camera **thẳng hàng** trước LiDAR (lệch ngang 0),
robot kê bánh (không cho tự lùi).
**Test / đo:**
- `/scan_full` tấm xốp: khớp đường mặt `x = 0.3538 − 0.0699·y` (77 điểm, RMS 0.8 mm, chéo −4.0°)
  → **tx = 0.3538 − 0.28 = 0.0738 m** (ống kính trước tâm quét; CAD cũ 0.052). Kiểm chéo với "3 cm":
  thân C1 ~5.6 cm → mép trước cách tâm ~2.8 cm + 3 cm + dày camera ≈ 7.3 cm.
- Ảnh tấm xốp phủ kín khung (ở 28 cm chỉ thấy ~26 cm ngang) → không có mép dọc nên không cho f/yaw.
  f/yaw lấy từ mẫu thật thùng carton cùng phiên (robot kê bánh, không đổi vị trí): LiDAR mép
  L(0.7965, +0.3594) R(0.8452, −0.2071), ảnh u = 114…590 px; với ty = 0 đo được →
  **f = 627.3 px (HFOV 54.1°), yaw = +8.26° (camera xoay sang trái)**.
- Overlay bằng code production: thùng carton — dải chấm phủ đúng mặt thùng, gap đúng mép trái;
  tấm xốp — 86 điểm trên tấm; `CameraLidarFusionWorker` chạy offscreen → `FUSION_OK`, 86 điểm.
- `pytest test/` → 223 passed, 12 failed (giống baseline `7eb78be`); `colcon build` PASS.
**Kết quả:** ĐẠT hiệu chuẩn ngang (x, y, yaw, f) từ số đo; extrinsic `xyz=[0.1766, 0, 0.1801]`,
`rpy=[0, 0, 0.14415]`. Dashboard không còn nút hiệu chuẩn.
**Tiếp theo:** người dùng mở lại `app.py`, bật “Hiển thị điểm LiDAR lên ảnh”, nhìn vật ở 0.5–2 m.
**Rủi ro / chưa làm:** 1 mẫu ngang nên không có phần dư tự kiểm (đúng nếu ty = 0 như người dùng
đo); z (= độ cao mặt quét) và pitch = 0 vẫn là giả định — LiDAR 2D không đo được; méo ống kính
chưa mô hình hoá. Yaw 8.3° là lớn — nếu camera bị chỉnh lại góc thì phải hiệu chuẩn lại (CLI).

## 2026-11-14 00:40 · Claude
**Phase:** 3 — hiệu chuẩn camera↔LiDAR không checkerboard, nhiều tư thế, ngay trong dashboard
**Đổi:** `src/mecanum_robot/mecanum_robot/camera_lidar_autocal.py` (mới) ·
`src/mecanum_robot/test/test_camera_lidar_autocal.py` (mới, 16 test) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` (nhóm "Hiệu chuẩn camera↔LiDAR": Chụp tư thế n/3,
Giải & lưu, Làm lại, thanh trượt Δz/Δpitch, Lưu tinh chỉnh; bỏ nút "Lưu ảnh calibration";
overlay dựng `optical←laser` từ YAML extrinsic + TF `base_link←laser`) ·
`src/mecanum_robot/mecanum_robot/ros_bridge.py` (`laser_in_base_matrix`) ·
`src/mecanum_robot/mecanum_robot/app.py` (`MECANUM_CAMERA_TF` đọc file người dùng trước) ·
`scripts/calibrate_camera_lidar.py` (viết lại thành CLI mỏng, nhiều `--pose`) ·
`src/mecanum_robot/scripts/calibrate_camera_intrinsics.py` (**xoá** — nguồn duy nhất ép ≥25 ảnh) ·
`docs/DECISIONS.md` (ADR-013) · `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `README.md`.
**Vì sao:** người dùng thấy chụp ≥25 ảnh checkerboard bất tiện; cách 1 tư thế (ADR-011) chạy tay
bằng CLI và về toán học **không tách được lệch ngang `ty` với `yaw`** (cùng một độ sâu) — giải
thích kết quả "camera lệch trái 9.5 cm" bị nghi ngờ ở entry 2026-11-12.
**Test:**
- `pytest test/test_camera_lidar_autocal.py` → 16 passed (cảnh tổng hợp: 3 tư thế khôi phục f, ty,
  yaw; nhiễu 1 px; 1 tư thế giữ ty cũ; 2 tư thế cùng độ sâu không ước lượng ty; dữ liệu lệch bị
  từ chối và ghi `calibration_valid: false`; mép LiDAR dưới 1 bước tia ≤4 mm; vật chạm mép ảnh bị
  từ chối; file ghi ra đọc lại được bằng `load_calibration/load_extrinsic` của fusion).
- Toàn bộ `pytest test/` → 223 passed, 12 failed; **12 lỗi giống hệt baseline `7eb78be`**
  (gamepad/kinematics/tf_tree, không liên quan), không có hồi quy.
- `colcon build --symlink-install --packages-select mecanum_robot` → PASS.
- GUI offscreen (Qt `offscreen`, stub ROS/camera): 3 lần Chụp → ĐẠT (f=680 px, RMS 1.5 px) →
  tự bật overlay → thanh trượt cập nhật `vertical_offset` → Lưu tinh chỉnh ghi z/pitch đúng.
- Dữ liệu thật (snapshot ustreamer + `/scan_full`, thùng carton 0.815 m): nhận đúng mép
  u=114…590 px dù tường sáng phía sau; overlay nằm trọn trên mặt thùng. Chưa chụp đủ 3 tư thế thật.
**Kết quả:** ĐẠT phần code/test/GUI; CHƯA nghiệm thu 3 tư thế trên robot thật bằng người dùng.
**Tiếp theo:** người dùng mở `app.py` → nhóm "Hiệu chuẩn camera↔LiDAR" → chụp 3 tư thế
(~0.6 / 0.9 / 1.3 m) → Giải & lưu → kéo Δz/Δpitch cho chấm nằm trên mặt vật → Lưu tinh chỉnh.
**Rủi ro / chưa làm:** méo ống kính chưa mô hình hoá (sai số rìa ảnh vài px); `cx` cố định ở tâm
(bị `yaw` hấp thụ, tương đương cho overlay ngang); z/pitch không quan sát được bằng LiDAR 2D nên
vẫn là tinh chỉnh bằng mắt. File cũ trong `src/mecanum_robot/config/` giữ làm mặc định; hiệu
chuẩn mới ghi ở `~/.config/mecanum_robot/` và được ưu tiên.

## 2026-11-14 00:15 · Claude
**Phase:** 0/2 — sửa ESP32/STM32/IMU/LiDAR OFFLINE trên dashboard sau khi flash lại thẻ nhớ Pi
**Đổi:** `pi/run_gateway.sh` (thêm lại `-e ROS_DISCOVERY_SERVER`) · `pi/compose.yaml` ·
`tools/fastdds/pi.xml`, `tools/fastdds/laptop.xml` (bỏ `initialPeersList`, về bản trước WIP) ·
`docs/DECISIONS.md` (ADR-012) · `tools/TUNNEL.md` · `docs/CLAIMS.md`.
**Vì sao:** migration Discovery Server → `initialPeers` của OpenCode (claim hết hạn 2026-11-13
01:45) bỏ dở: Pi đã bỏ `ROS_DISCOVERY_SERVER` nhưng `app.py` laptop vẫn là client của server
`10.200.0.1:11812` → hai bên không thấy nhau. Thêm nữa `initialPeers` không cổng chỉ dò
participant 0–3 (`maxInitialPeersRange`=4) nên `hardware_bridge`/`mit_control_server` không bao giờ
lộ ra. Lý do ban đầu của migration ("topic list rỗng") là do CLI thiếu `ROS_SUPER_CLIENT=TRUE`.
**Test:** sau khi tạo lại container trên Pi, từ laptop với env của app
(`ROS_DISCOVERY_SERVER=10.200.0.1:11812 ROS_SUPER_CLIENT=TRUE` + `laptop.xml`):
`ros2 topic list` thấy `/robot/bridge/{esp32,stm32}/{rx,tx}`, `/robot/hardware/status`,
`/scan_full`, `/imu/data_raw`; `ros2 topic hz /scan_full` = 10.04 Hz, `/imu/data_raw` = 24.5 Hz;
`/robot/bridge/stm32/tx` Subscription count = 1; `/robot/hardware/status`:
`esp32_connected: true (921600)`, `stm32_connected: true`, `lidar_age_s 0.09`, không lỗi.
**Kết quả:** ĐẠT đường DDS; người dùng cần mở lại `app.py` để dashboard nhận lại.
**Tiếp theo:** mở `app.py`, kiểm tra 4 đèn ESP32/STM32/IMU/LiDAR ONLINE.
**Rủi ro / chưa làm:** Pi vừa flash lại thẻ (2026-11-13): đã cài lại Docker, image, tunnel phía Pi,
ustreamer, timesyncd→laptop, CPU performance — xem `tools/TUNNEL.md` mục khôi phục.

## 2026-11-12 23:17 · OpenCode
**Phase:** 3 — hiệu chuẩn camera↔LiDAR bằng chính LiDAR, bỏ quy trình 25 ảnh checkerboard.
**Đổi:** `scripts/calibrate_camera_lidar.py` (mới),
`src/mecanum_robot/config/camera_intrinsics.yaml` (mới, `calibration_valid: true`),
`src/mecanum_robot/config/camera_lidar_extrinsics.yaml` (mới, `calibration_valid: true`),
`src/mecanum_robot/config/camera_lidar_fusion.yaml` (bật `enabled`/`overlay_enabled`),
`src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` (sửa `camera_optical_joint`),
`src/mecanum_robot/test/test_tf_tree.py` (kỳ vọng rpy mới), `docs/CHANGELOG.md`,
`docs/STATUS.md`, `docs/DECISIONS.md`, `docs/CLAIMS.md`.
**Vì sao:** Không có thước dài và không muốn chụp 25 tấm ảnh. LiDAR đã biết vị trí tuyệt đối
của mọi mặt phẳng đứng, nên chỉ cần một vật phẳng nhìn thấy bởi cả hai cảm biến: LiDAR cho
chiều rộng/vị trí thật, ảnh cho số pixel, mô hình pinhole cho ra `f` và độ lệch ngang.
**Test:** `python3 scripts/calibrate_camera_lidar.py --scan … --snapshot …` → khớp 3 ràng buộc
(2 biên + tâm) với residual 0.00 px, overlay kiểm chứng bằng mắt: đường chiếu nằm đúng trên
mặt vật hiệu chuẩn (u 100..575, v≈235). Nghiệm thu end-to-end bằng chính code production
(`load_calibration`/`load_extrinsic`/`project_laser_points`) với snapshot + `/scan_full` mới:
87 điểm chiếu, `u 9..587`, `v = 240`. `pytest test_tf_tree::…camera_tf… test_camera_lidar_fusion.py`
→ 9 passed. 3 test khác của `test_tf_tree.py` FAIL sẵn do thay đổi wheel/middle-frame chưa
commit của Codex, không liên quan entry này. `colcon build --symlink-install --packages-select
mecanum_robot` → PASS (1.11 s); Xacro sinh đúng `rpy="-1.57079632679 0 -1.57079632679"`.
`tools/docs_check.sh` → PASS (0 lỗi, 0 cảnh báo).
**Kết quả:** ĐẠT phần source + hiệu chuẩn sơ bộ: `f = 673 px` (HFOV 50.9°), extrinsic
`camera_link` trong `base_link` = `[0.1548, 0.0950, 0.1801]`, `rpy = [0, 0, 0]`.
**Phát hiện quan trọng:** `camera_optical_joint` cũ dùng `rpy=(+π/2, 0, +π/2)`, ma trận sinh ra
là `[[0,0,1],[1,0,0],[0,1,0]]` — lật 180° trong mặt phẳng ảnh so với ma trận mà
`test_camera_lidar_fusion.py` kỳ vọng (`laser +X → optical +Z`, `laser +Y → optical −X`). Nếu
không sửa, mọi overlay sẽ bị xoay 180° và không thể hiệu chuẩn. Đã đổi sang `(−π/2, 0, −π/2)`.
**Tiếp theo:** Chạy `app.py` với `MECANUM_CAMERA_TF=1`, bật checkbox overlay, kiểm tra vật ở
0.5/1.0/2.0 m; nếu lệch dọc thì chỉnh `z` trong extrinsic theo bước 2–3 cm; nếu lệch ngang thì
chạy lại script với `--u-left/--u-right/--u-center` đo lại. Sau đó xử lý P0 DDS (migration
`initialPeers`) đang chờ.
**Rủi ro / chưa làm:** (1) `z` và `pitch` chỉ bị chặn trong cửa sổ ±5 cm bởi mặt phẳng scan cắt
vật, chưa đo bằng thước. (2) Chưa đo `cx/cy` và méo ống kính — giả định tâm ảnh, distortion = 0.
(3) Chưa chạy `app.py` nên overlay chưa được nhìn thấy trong GUI (chỉ nghiệm thu bằng ảnh
overlay sinh từ chính code production). (4) Chưa commit vì cây làm việc đang chứa thay đổi chưa
commit của Codex (`launch/**`, `dashboard.py`, fusion) — không commit hộ.
(5) Nghi vấn cần xác nhận vật lý: phép giải cho camera lệch **+9.5 cm sang trái** trục LiDAR;
nếu nhìn robot thấy camera gần như giữa thì cần đo lại `u_left/u_right` và chạy lại script.

## 2026-11-11 00:37 · Codex
**Phase:** 3 — sửa khởi tạo fusion camera và launch RViz 2D.
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py`,
`src/mecanum_robot/mecanum_robot/camera_lidar_fusion.py`,
`src/mecanum_robot/test/test_camera_lidar_fusion.py`,
`src/mecanum_robot/launch/desktop.launch.py`, `laptop.launch.py`, `display.launch.py`,
`core.launch.py`, `docs/STATUS.md`, `docs/CHANGELOG.md`, `docs/CLAIMS.md`.
**Vì sao:** Ảnh cho thấy camera HTTP hoạt động nhưng fusion tìm YAML trong sai thư mục; ROS
launch log cho thấy `robot_description` bị parse XML như YAML nên launch dừng trước RViz 2D.
**Test:** Python syntax PASS; 8 unittest fusion PASS; `colcon build --symlink-install
--packages-select mecanum_robot` PASS sau 1 phút 1 giây; `tools/docs_check.sh` PASS.
**Kết quả:** Hai lỗi source đã sửa. Calibration mẫu vẫn `calibration_valid: false`; camera gốc
vẫn hiển thị, fusion chờ calibration thật. Runtime chưa restart nên chưa xác nhận RViz/overlay.
**Tiếp theo:** Khi app được khởi chạy, xác nhận RViz mapping mở và fusion báo
`WAITING_CALIBRATION`; hiệu chuẩn intrinsic/extrinsic trước khi bật overlay.
**Rủi ro / chưa làm:** Không khởi động lại robot/app; chưa có intrinsic/extrinsic thực đo.

## 2026-11-11 00:27 · Codex
**Phase:** 3 — nền tảng Camera–LiDAR geometric overlay, mặc định tắt.
**Đổi:** `src/mecanum_robot/mecanum_robot/camera_lidar_fusion.py` (mới) ·
`src/mecanum_robot/mecanum_robot/http_mjpeg_camera.py` ·
`src/mecanum_robot/mecanum_robot/ros_bridge.py` ·
`src/mecanum_robot/mecanum_robot/dashboard.py` ·
`src/mecanum_robot/mecanum_robot/app.py` ·
`src/mecanum_robot/launch/laptop.launch.py` · `src/mecanum_robot/launch/desktop.launch.py` ·
`src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` ·
`src/mecanum_robot/config/camera_lidar_fusion.yaml` (mới) ·
`src/mecanum_robot/config/camera_intrinsics.yaml` (mới, invalid placeholder) ·
`src/mecanum_robot/config/camera_lidar_extrinsics.yaml` (mới, invalid placeholder) ·
`src/mecanum_robot/scripts/calibrate_camera_intrinsics.py` (mới) ·
`src/mecanum_robot/test/test_camera_lidar_fusion.py` (mới) ·
`docs/DECISIONS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** Cần xem phép đo C1M1 trực tiếp trên cùng ảnh camera mà không gửi ảnh qua DDS,
không mở kết nối HTTP thứ hai và không thay đổi pipeline LiDAR hay điều khiển.
**Test:** Python `py_compile` PASS · `unittest` 7/7 PASS · Xacro default-off/enable PASS ·
`colcon build --symlink-install --packages-select mecanum_robot` PASS.
**Kết quả:** CHƯA ĐẠT nghiệm thu thực tế: overlay bật được về mặt code nhưng file calibration
mặc định invalid; chưa có intrinsics/extrinsics đo thật, chưa chạy runtime/static obstacle test.
**Tiếp theo:** Lưu ≥25 ảnh checkerboard đa góc từ dashboard, tạo intrinsic YAML; đo và xác nhận
`T_camera_optical_laser`; sau đó bật overlay và kiểm tra các vật cản giữa/trái/phải ở khoảng cách đo.
**Rủi ro / chưa làm:** Dashboard và fusion có mailbox frame độc lập để tránh mất mẫu do consumer UI.
Timestamp HTTP là thời điểm nhận frame, không phải exposure. Camera TF
chỉ được thêm khi bật rõ `MECANUM_CAMERA_TF=1` với pose hợp lệ; hiện mặc định chưa thêm. Chưa có
motion compensation, ROS `/scene`, detector hay đo runtime camera/LiDAR trong lượt này.

## 2026-11-10 23:14 · Codex
**Phase:** 0 — chẩn đoán timestamp IMU và lỗi TF hiển thị RViz.
**Đổi:** `src/mecanum_robot/mecanum_robot/imu_timestamp_sync.py` ·
`src/mecanum_robot/mecanum_robot/laptop_controller.py` · `docs/STATUS.md` ·
`docs/PLAN_CAMERA_LIDAR_AI.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Log gọi delta giữa giờ laptop lúc callback và timestamp nguồn là “lệch đồng hồ”, dù đại lượng này còn gồm trễ một chiều mạng/lịch xử lý. RViz có một lần yêu cầu TF mới hơn cache khoảng 49,9 ms.
**Test:** Chưa chạy build/test và không restart `app.py`; tiến trình đang chạy theo log người dùng. Đã đối chiếu công thức timestamp với code, tần số EKF 20 Hz và log RViz.
**Kết quả:** Đã sửa nhãn cảnh báo IMU để mô tả delta timestamp/tuổi mẫu lúc nhận; tăng backdate 100→200 ms chỉ cho `/scan/visual`. `/scan/local` cho SLAM/Nav2 không đổi. Chưa xác nhận runtime.
**Tiếp theo:** Khi người dùng chủ động khởi động lại app, theo dõi xem cảnh báo RViz lặp lại không; không chỉnh đồng hồ chỉ dựa trên delta nhận mẫu.
**Rủi ro / chưa làm:** Scan RViz hiển thị lùi thêm 100 ms (chỉ ảnh hưởng trực quan); build/runtime chưa xác minh. Đã đồng bộ source và tài liệu sang `C:\Users\Admin\Downloads\DoAn_XeTuHanh_ROS2_docs`, không xóa tệp riêng ở thư mục đích.

---

## 2026-11-10 21:50 · Codex
**Phase:** 1 — chẩn đoán camera sau khi ESP32/STM32/IMU/LiDAR hồi phục.
**Đổi:** `docs/STATUS.md` · `docs/CLAIMS.md` · `docs/CHANGELOG.md`.
**Vì sao:** Dashboard báo kích thước frame không hợp lệ; cần phân biệt lỗi parser/portproxy với dữ liệu đầu vào rỗng.
**Test:** Đọc stream HTTP trực tiếp: 200 multipart, part đầu `Content-Length: 0`; snapshot 200, JPEG `Content-Length: 0`, `X-UStreamer-Online: true`. Pi V4L2 chọn MJPG 640×480 và quảng bá mode MJPG/YUYV. Log ustreamer có client từ Windows; các lần đọc bị đóng khi client retry frame rỗng.
**Kết quả:** CHƯA ĐẠT video. HTTP/portproxy, URL và multipart header hoạt động; Pi không đưa payload hình nên QImage không thể giải mã. Đây không phải lỗi ROS/DDS hay kích thước giới hạn 4 MiB trong client.
**Tiếp theo:** Thử webcam ở USB3 trực tiếp, cáp khác hoặc hub cấp nguồn; kiểm tra `/snapshot` có `Content-Length` dương trước khi sửa thêm client.
**Rủi ro / chưa làm:** Không thay đổi code và không restart app/service; frame vẫn rỗng. User xác nhận các luồng ESP32, STM32, IMU và LiDAR hoạt động.

---

## 2026-11-10 21:25 · Codex
**Phase:** 0 — khôi phục đường quản trị Pi và reconnect gateway qua tunnel.
**Đổi:** `src/mecanum_robot/mecanum_robot/app.py` · `scripts/install_camera_media.sh` · `docs/STATUS.md` · `docs/CLAIMS.md` · `tools/TUNNEL.md` · `docs/CHANGELOG.md`.
**Vì sao:** Prefix `MECANUM_PI_HOST=quan@10.200.0.2` chỉ tồn tại ở lệnh installer; app tiếp tục mặc định SSH tới `192.168.137.67`, route này chọn `eth0` và timeout. Pi container sống nhưng Pi DDS graph không thấy IMU/status/scan; scan throttle báo không có đầu vào.
**Test:** `colcon build --symlink-install --packages-select mecanum_robot` → PASS; `bash -n scripts/install_camera_media.sh` và `git diff --check` → PASS. Đọc route/service/container/topic graph/log Pi; không restart tiến trình đang dùng.
**Kết quả:** Source đã đổi app và installer sang SSH `quan@10.200.0.2`. Installer cập nhật/restart tunnel trước Windows portproxy, để lỗi camera không bỏ dở việc sửa đường DDS. CHƯA ĐẠT runtime: cần restart app để code mới SSH và reconnect gateway.
**Tiếp theo:** Dừng app hiện tại, khởi động `python3 app.py`, xác nhận log `Pi gateway đã được khởi động sau tunnel`, sau đó kiểm tra publisher/message status, IMU và scan.
**Rủi ro / chưa làm:** Không dừng app người dùng; không restart gateway trong khi app đang điều khiển; camera portproxy chưa xác nhận.

---

## 2026-11-10 21:15 · Codex
**Phase:** 0 — chẩn đoán luồng IMU qua tunnel/DDS; sửa lỗi khởi chạy installer.
**Đổi:** `scripts/install_camera_media.sh` · `docs/STATUS.md` · `docs/CLAIMS.md` · `docs/CHANGELOG.md` · `tools/TUNNEL.md`.
**Vì sao:** Installer source ROS Humble dưới `set -u` và dừng ở `AMENT_TRACE_SETUP_FILES`; trong app, Madgwick chờ IMU dù Pi log báo ICM-20948 đọc chip ID và hiệu chuẩn xong.
**Test:** Đã xem route (`192.168.137.67` chọn `eth0`, `10.200.0.2` chọn `tun0`), trạng thái tunnel/gateway và endpoint DDS; laptop thấy 0 publisher trên `/imu/data_raw` và `/robot/hardware/status`; Pi ICM log `WHO_AM_I=0xEA`. Chưa restart app/gateway.
**Kết quả:** CHƯA ĐẠT runtime. Installer đã tạm tắt `nounset` khi source Humble; chẩn đoán hiện chỉ ra dữ liệu không tới laptop qua DDS, chưa chứng minh lỗi cảm biến.
**Tiếp theo:** Khi người dùng dừng app, chạy installer với `MECANUM_PI_HOST=quan@10.200.0.2` qua tunnel còn sống để cài source tunnel có route Pi `/32` qua `tun0`, rồi xác minh publisher/message DDS hai đầu và camera snapshot.
**Rủi ro / chưa làm:** Phiên app đang mở được giữ nguyên; chưa thay route runtime, restart tunnel/gateway, xác minh message sau sửa hoặc kiểm tra snapshot.

---

## 2026-11-10 16:43 · Codex
**Phase:** 1 — tách camera HTTP khỏi tun0 và khôi phục SSH quản trị Pi
**Đổi:** `pi/mecanum-media.service` · `pi/install_mecanum_media.sh` · `scripts/install_camera_media.sh` · `tools/windows/install_camera_portproxy.ps1` · `tools/systemd/pi-tunnel-run.sh` · `src/mecanum_robot/mecanum_robot/dashboard.py` · `docs/DECISIONS.md` · `docs/STATUS.md` · `tools/TUNNEL.md` · `docs/CLAIMS.md`.
**Vì sao:** Log mới xác nhận service ustreamer chạy nhưng `app.py` SSH tới Pi timeout sau khi route Wi‑Fi được bỏ; video phải tách khỏi tunnel mà vẫn giữ quản trị Pi hoạt động.
**Test:** Chưa chạy build hoặc triển khai lại trong lượt này vì app.py đang chạy theo log người dùng; đã rà lại log và source hiện có.
**Kết quả:** CHƯA ĐẠT runtime. Source giữ route SSH Pi `/32` qua `tun0`, chuyển media qua Windows portproxy, tự build dashboard trong installer, dùng format MJPEG của driver và yêu cầu snapshot thành công trước khi báo cài xong.
**Tiếp theo:** Dừng app.py, chạy `./scripts/install_camera_media.sh`, rồi mở `python3 app.py`; nếu preflight báo lỗi, nội dung sẽ phân biệt route/proxy với việc Pi không có frame.
**Rủi ro / chưa làm:** Chưa kiểm chứng portproxy/snapshot hoặc hình ảnh trong app; installer sẽ restart tunnel nên không chạy khi app/dashboard đang hoạt động.

## 2026-11-10 16:40 · Codex
**Phase:** 1 — cài gói camera offline trực tiếp
**Đổi:** `pi/install_mecanum_media.sh` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Lần chạy gần nhất cho thấy APT vẫn tìm gói trên Debian mirror dù `.deb` đã chép vào `/tmp`.
**Test:** Chưa chạy lại; log cho thấy APT in `Unable to fetch some archives` và dừng trước khi cài service.
**Kết quả:** CHƯA ĐẠT runtime; dùng `dpkg -i` cài thẳng gói ARM64, kiểm tra package state rồi mới cài service.
**Tiếp theo:** Dừng app.py, chạy lại installer và xem xác nhận `mecanum-media.service` hoạt động.
**Rủi ro / chưa làm:** Chưa cài service/route; nếu còn dependency thiếu thì `--no-download --fix-broken` sẽ báo rõ và cần bổ sung gói đó.

## 2026-11-10 16:37 · Codex
**Phase:** 1 — sửa cài gói ARM64 ngoại tuyến cho Pi
**Đổi:** `scripts/install_camera_media.sh` · `pi/install_mecanum_media.sh` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** APT không nhận gói staging vì tên file còn URL-encoded và đường dẫn dưới `/home/quan` không cho user `_apt` đọc.
**Test:** Chưa chạy lại; lần cài gần nhất cho thấy APT bỏ qua local `.deb` và tiếp tục truy cập Debian mirror.
**Kết quả:** CHƯA ĐẠT runtime; tên file được decode, gói được staging vào `/tmp`, APT bật `--no-download` để không fallback ra Internet.
**Tiếp theo:** Dừng app.py, chạy lại `./scripts/install_camera_media.sh`, rồi mở app.
**Rủi ro / chưa làm:** Chưa cài service hoặc route; cần xác nhận gói offline cài thành công và camera có frame.

## 2026-11-10 16:34 · Codex
**Phase:** 1 — cài ustreamer khi Pi không có Internet
**Đổi:** `scripts/install_camera_media.sh` · `pi/install_mecanum_media.sh` · `docs/CHANGELOG.md` · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** Pi không truy cập được Debian mirror, nên installer tải đúng các gói ARM64 trên laptop rồi chép qua SSH.
**Test:** Chưa chạy lại; Pi install trước dừng tại lỗi kết nối mirror, còn app.py đang chạy.
**Kết quả:** CHƯA ĐẠT runtime; quy trình offline đã được thêm nhưng cần dừng app rồi chạy installer mới.
**Tiếp theo:** Dừng app.py, chạy lại `./scripts/install_camera_media.sh`; installer tải gói qua laptop, cài service Pi và sau đó cập nhật tunnel.
**Rủi ro / chưa làm:** Laptop cần truy cập được Debian mirror; camera trước đó chưa phát payload video.

## 2026-11-10 16:16 · Codex
**Phase:** 1 — tự kết nối camera khi mở dashboard
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Bỏ thao tác nút kết nối; dashboard tự mở luồng khi khởi động, URL sửa xong nhấn Enter để kết nối lại.
**Test:** Chưa build hoặc chạy app; route trong ảnh vẫn qua `tun0` và lần triển khai đã bị chặn do app còn hoạt động.
**Kết quả:** CHƯA ĐẠT runtime; nút đã bỏ, khởi động tự động vẫn cần route Wi‑Fi trực tiếp và Pi camera stream.
**Tiếp theo:** Dừng app, build package, chạy `./scripts/install_camera_media.sh`, rồi khởi chạy app để xem ảnh.
**Rủi ro / chưa làm:** Bỏ nút không thể tự thay đổi route có quyền quản trị; camera từng trả về payload rỗng.

## 2026-11-10 16:15 · Codex
**Phase:** 1 — hoàn thiện bước triển khai camera HTTP
**Đổi:** `scripts/install_camera_media.sh` (mới) · `tools/TUNNEL.md` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Có một lệnh cài service camera trên Pi và tunnel route trên WSL, đồng thời chặn triển khai khi dashboard còn chạy.
**Test:** Chưa chạy build; lần gọi installer bị dừng an toàn vì app.py/dashboard vẫn đang chạy. Camera hiện được đo là chưa phát payload.
**Kết quả:** CHƯA ĐẠT runtime; installer sẵn sàng, kiểm tra app trước khi khởi động lại tunnel và tài liệu có bước build.
**Tiếp theo:** Dừng app.py, chạy `colcon build --symlink-install --packages-select mecanum_robot`, rồi `./scripts/install_camera_media.sh`; sau đó mở `python3 app.py` và kiểm tra hình.
**Rủi ro / chưa làm:** Chưa cài service hoặc route vào máy; camera cần phát được frame trước khi dashboard có hình.

## 2026-11-10 16:03 · Codex
**Phase:** 1 — hiển thị camera qua HTTP trực tiếp
**Đổi:** `src/mecanum_robot/mecanum_robot/http_mjpeg_camera.py` (mới) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` ·
`src/mecanum_robot/mecanum_robot/ros_bridge.py` · `pi/mecanum-media.service` (mới) ·
`pi/install_mecanum_media.sh` (mới) · `tools/systemd/pi-tunnel-run.sh` ·
`tools/systemd/pi-tunnel-keepalive.sh` · `tools/TUNNEL.md` · `docs/DECISIONS.md` ·
`docs/GOAL.md` · `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `docs/CLAIMS.md`.
**Vì sao:** Video được xem trong app mà không gửi frame qua DDS hoặc tunnel.
**Test:** Chưa chạy; camera Pi hiện được báo cáo trả payload 0 byte, còn service Pi và script tunnel mới chưa cài vào runtime.
**Kết quả:** CHƯA ĐẠT runtime; client HTTP, mailbox một frame, service ustreamer và thay đổi route đã được viết.
**Tiếp theo:** Cài `pi/install_mecanum_media.sh` trên Pi; cài hai script tunnel mới vào WSL và restart tunnel khi app dừng; sau đó mở `python3 app.py`.
**Rủi ro / chưa làm:** Camera có thể vẫn không phát frame; WSL hiện route `192.168.137.67` qua `tun0` tới khi thay script systemd.

## 2026-11-10 16:10 · OpenCode
**Phase:** 0 — chẩn đoán camera + khôi phục LiDAR/DDS
**Đổi:** `docs/CAMERA_DIAGNOSIS.md` (mới) · `docs/STATUS.md` (viết lại) ·
`docs/CHANGELOG.md` (entry này). **Không sửa mã nguồn.**
Thay đổi runtime trên Pi (không sửa file): `date -u -s` (đặt lại giờ),
`docker restart mecanum_hardware_gateway`.
**Vì sao:** camera không ra frame; đồng hồ Pi lệch 6 ngày; LiDAR ngừng publish.
**Test:**
- `v4l2-ctl --stream-mmap --stream-to` ở 6 độ phân giải × MJPG/YUYV → **0 byte** mọi trường hợp.
- `usbmon` bus 1, dev camera: isoc-IN `ep 0x84` trả header UVC 12 byte, payload 0.
  → loại trừ DDS/tunnel/driver/autosuspend/audio/enumerate; kết luận lỗi phía thiết bị.
- Sau khi đặt giờ + restart container: `ros2 node list` thấy 6 node Pi; log có
  `First LiDAR scan received: samples=720`; ESP32/STM32/ICM-20948 khởi tạo OK.
- `ros2 topic list` vẫn rỗng (SEDP không qua discovery server) — **chưa đạt**.
**Kết quả:** CHƯA ĐẠT — camera chờ thao tác vật lý; DDS topic graph còn lỗi.
**Tiếp theo:** user thử camera ở cổng USB3 trực tiếp / laptop Windows / hub có nguồn;
chốt hướng sửa DDS (discovery server vs `initialPeers`).
**Rủi ro / chưa làm:** giờ Pi chưa bền (không NTP, không RTC); chưa prune Docker;
chưa bỏ route `/32`.

## 2026-11-10 15:05 · OpenCode
**Phase:** 0 — chuẩn bị (tài liệu, chưa sửa code)
**Đổi:** `AGENTS.md` (mới) · `docs/GOAL.md` (mới) · `docs/STATUS.md` (mới) ·
`docs/CHANGELOG.md` (mới) · `docs/DECISIONS.md` (mới) · `docs/CLAIMS.md` (mới) ·
`docs/PLAN_CAMERA_LIDAR_AI.md` (mới) · `tools/docs_check.sh` (mới) ·
`COORDINATION.md` (viết lại thành pointer) · `README.md` + `PROJECT_STATE_AND_RECOVERY.md`
(thêm khối link đầu file) · `.gitignore` (thêm build firmware, .codex)
**Vì sao:** hai agent (Codex + OpenCode) cần một nguồn sự thật chung về mục tiêu,
trạng thái và lịch sử thay đổi; trước đó repo không có `AGENTS.md` và không có git.
**Test:** `tools/docs_check.sh` → xem kết quả lần chạy đầu.
**Kết quả:** ĐẠT — bộ tài liệu phối hợp đã có.
**Tiếp theo:** Phase 0 — làm camera ra frame (`ffmpeg` MJPG/YUYV + kiểm tra nguồn USB),
sau đó LiDAR và DDS.
**Rủi ro / chưa làm:** chưa thực thi thay đổi nào trên robot; toàn bộ số đo trong
`docs/STATUS.md` là từ audit read-only.
