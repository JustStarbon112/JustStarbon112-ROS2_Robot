# AGENTS.md — ĐỌC FILE NÀY TRƯỚC KHI SỬA BẤT CỨ THỨ GÌ

Repo: `DoAn_XeTuHanh_ROS2` · ROS 2 Humble · robot mecanum 4 bánh.
Đây là **cửa ngõ chung cho mọi agent** (Codex, OpenCode, Claude, người mới). Không tạo
bản riêng cho từng agent — mọi thứ nằm ở đây và trỏ tới `docs/`.

---

## 0. Định hướng 30 giây

- **Pi 4 8GB (`quan@192.168.137.67`)** = gateway thuần: ESP32 (USB), STM32 (UART GPIO),
  IMU ICM-20948, LiDAR SLAMTEC C1, camera USB. **Không chạy AI, không chạy thuật toán nặng.**
- **Laptop (WSL2, i7-13650HX + RTX 4050 6GB)** = bộ não: odometry, Madgwick + EKF,
  SLAM Toolbox/AMCL, Nav2 (MPPI), RViz2, dashboard PyQt5, **và toàn bộ AI**.
- Hai máy nối qua Wi-Fi; ROS 2 DDS đi qua tunnel `tun0` (`10.200.0.1` ⇄ `10.200.0.2`),
  `ROS_DOMAIN_ID=17`, discovery server `10.200.0.1:11812`.
- Mã nguồn sửa **trên laptop**. Pi chỉ là bản deploy (`scripts/deploy_to_pi.sh`).

---

## 1. Đọc theo thứ tự (bắt buộc)

| # | File | Nội dung |
|---|---|---|
| 1 | `docs/GOAL.md` | Mục tiêu cuối cùng + định nghĩa HOÀN THÀNH. Không được đảo ngược. |
| 2 | `docs/STATUS.md` | Đang ở phase nào, ai đang làm gì, số đo mới nhất, blocker. |
| 3 | `docs/DECISIONS.md` | Các quyết định kiến trúc đã chốt (ADR). |
| 4 | `docs/CHANGELOG.md` | Các entry gần nhất — biết agent trước đã làm gì. |
| 5 | `docs/PLAN_CAMERA_LIDAR_AI.md` | Kế hoạch kỹ thuật đầy đủ + số đo audit 2026-11-10. |
| 6 | `docs/CAMERA_DIAGNOSIS.md` | Bằng chứng camera hỏng ở tầng thiết bị + cách kiểm tra. |

Chỉ mở `README.md` / `PROJECT_STATE_AND_RECOVERY.md` khi cần chi tiết sâu.

---

## 2. Luật bất biến (vi phạm = sai hướng dự án)

1. **Pi là gateway.** Không thêm AI, model, YOLO, LLM… lên Pi.
2. **Ảnh không đi qua DDS và không đi qua tunnel.** Video dùng HTTP thẳng (`:8080`).
3. **AI không gửi lệnh thẳng xuống serial.** Mọi lệnh đi qua `laptop_controller`
   (`/robot/command`, mode arbiter). Lệnh NL dùng `/cmd_vel_nl` + mode `NL`.
4. **Mọi tính năng mới mặc định TẮT** (launch arg / param `default=false`).
   Không bật thì robot phải chạy y hệt hiện trạng.
5. **Không đổi cơ chế an toàn** (arbiter mode, motion guard, watchdog, stale-check,
   giới hạn tốc độ, chiều encoder, trim bánh) nếu không có ADR mới trong `DECISIONS.md`.
6. **Chỉ một chủ sở hữu `map→odom`** tại một thời điểm (một SLAM hoặc một AMCL).

---

## 3. Quy trình bắt buộc mỗi lần sửa code

**Trước khi sửa**

1. Đọc 5 file ở mục 1.
2. Ghi claim vào `docs/CLAIMS.md`: khu vực file + tên agent + giờ bắt đầu/hết hạn.
3. Nếu khu vực đã bị agent khác claim còn hạn → **dừng, báo user**, không tự phá.

**Sau khi sửa**

4. Chạy test tối thiểu (mục 6).
5. Append 1 entry vào `docs/CHANGELOG.md` theo template.
6. Cập nhật `docs/STATUS.md` (phase, số đo, việc tiếp theo, blocker).
7. Cập nhật tài liệu Tier 2 nếu có đổi hành vi/kiến trúc (bảng mục 4).
8. Xoá claim của mình trong `docs/CLAIMS.md`.
9. Chạy `tools/docs_check.sh` — phải PASS.

> Sửa code xong mà không cập nhật `CHANGELOG.md` + `STATUS.md` bị coi là **chưa hoàn thành**.

---

## 4. Cập nhật tài liệu theo tầng

| Tier | File | Khi nào |
|---|---|---|
| 0 | `docs/GOAL.md` | gần như không; chỉ khi user đổi mục tiêu |
| 1 | `docs/CHANGELOG.md`, `docs/STATUS.md`, `docs/CLAIMS.md` | **mỗi lần sửa code** |
| 2 | `README.md`, `PROTOCOL.md`, `tools/TUNNEL.md`, `docs/PLAN_*.md` | đổi hành vi / protocol / topic / kiến trúc |
| 2 | `PROJECT_STATE_AND_RECOVERY.md` | đổi an toàn, PID, arbiter, watchdog, TF tree |
| 3 | `docs/DECISIONS.md` | có quyết định kiến trúc mới |
| 4 | md chuyên đề: `src/mecanum_robot/TF_AUDIT_*`, `ODOMETRY_CALIBRATION_*`, `WHEEL_NOISE_FIX_*`, `LIDAR_ORIENTATION_*`, `CHECKPOINT_esp32_fix.md`, `docs/labview_*`, `firmware/README.md` | chỉ khi làm đúng chủ đề đó |

---

## 5. Tham chiếu nhanh

| Thứ | Giá trị |
|---|---|
| Pi | `quan@192.168.137.67` (user `quan`) |
| Container ROS trên Pi | `mecanum_hardware_gateway` — image `mecanum-robot-humble:local`, network host |
| Config Pi | `src/mecanum_robot/config/robot.yaml` → mount `/robot_config/robot.yaml` |
| Launch trên Pi | `ros2 launch mecanum_robot robot.launch.py camera:=false lidar:=true` |
| Chạy toàn hệ trên laptop | `python3 app.py` (dashboard + RViz) |
| Build | `colcon build --packages-select mecanum_robot` |
| Deploy Pi | `scripts/deploy_to_pi.sh` |
| Log Pi | `docker logs mecanum_hardware_gateway` · `journalctl -u mecanum-media` |

### Topic chính

| Topic | Chiều | Ý nghĩa |
|---|---|---|
| `/robot/bridge/esp32/rx` `/tx` | 2 chiều | JSON tới/từ ESP32 |
| `/robot/bridge/stm32/rx` `/tx` | 2 chiều | JSON tới/từ STM32 |
| `/robot/hardware/status` | Pi → laptop | trạng thái cổng nối |
| `/scan_full` → `/scan` → `/scan/local` | Pi → laptop | LiDAR thô → throttle → re-stamp |
| `/imu/data_raw` → `/imu/data_raw_local` | Pi → laptop | IMU thô → re-stamp theo đồng hồ laptop |
| `/odom`, `/odom_raw`, `/joint_states` | laptop | odometry |
| `/amcl_pose`, `/map` | laptop | định vị & bản đồ |
| `/robot/command` | UI → controller | lệnh JSON (`target`, `command`) |
| `/cmd_vel_nl` | AI → controller | lệnh từ NL (mode `NL`) — **chưa tồn tại, sẽ thêm** |
| `/scene` | AI | mô tả cảnh (nhãn + góc + khoảng cách) — **chưa tồn tại, sẽ thêm** |

---

## 6. Test tối thiểu trước khi ghi CHANGELOG

- Python: `python3 -m py_compile <file>` (và `pytest` nếu file có test).
- ROS node: launch được, `ros2 topic hz` đúng tần số, không traceback trong 60 s.
- Pi: `docker logs` không lỗi, `vcgencmd get_throttled` = `0x0`.
- Đụng network/tunnel: đo lại `ping` + `/proc/net/dev`, ghi số vào `STATUS.md`.

---

## 7. Trạng thái hiện tại

Xem `docs/STATUS.md`. Tóm tắt 2026-11-14 00:45:
- ✅ Pi đã flash lại thẻ nhớ và khôi phục (runbook: `tools/TUNNEL.md` cuối file).
- ✅ **LiDAR / ESP32 / STM32 / IMU / camera đều chạy**; DDS giữ Discovery Server (ADR-012) —
  lệnh `ros2` CLI phải có `ROS_SUPER_CLIENT=TRUE`.
- ✅ Giờ Pi bền: `systemd-timesyncd` lấy giờ laptop `10.200.0.1` mỗi lần boot.
- ✅ Camera↔LiDAR đã hiệu chuẩn bằng số đo thật (ADR-014: f 627 px, camera 7.38 cm trước LiDAR,
  yaw +8.3°); dashboard không còn nút hiệu chuẩn.
- ✅ `pytest test/` 239 passed, 0 failed (12 test lỗi thời đã cập nhật 2026-11-14).
- ✅ 4 bánh quay đều: PID Kp 0.5 / Ki 2.0, trim 0 (ADR-015) — 8 hướng 60 RPM lệch ≤ 1.6 %.
Chi tiết + số đo: `docs/PLAN_CAMERA_LIDAR_AI.md`, `docs/STATUS.md`.
