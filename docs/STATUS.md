# TRẠNG THÁI HIỆN TẠI

> File này **rewrite mỗi lần sửa code**. Giữ dưới ~130 dòng. Lịch sử chi tiết ở `CHANGELOG.md`.
>
> Cập nhật: **2026-11-10 16:10 · OpenCode**
> Phase: **0 — đang làm** (camera bị chặn ở phần cứng; phần còn lại của Phase 0 đã xong)

---

## 1. Đang ở đâu

| Phase | Nội dung | Trạng thái |
|---|---|---|
| **0** | Camera ra frame · LiDAR · đồng bộ giờ · dọn hệ thống | 🟡 **LiDAR + giờ OK, camera chờ thao tác vật lý** |
| 1 | Tách media plane (ustreamer HTTP, bỏ route `/32`, 5 GHz) | ⬜ chưa |
| 2 | Khoá control plane (scan 5 Hz, QoS, log rotate) | ⬜ chưa |
| 3 | Camera + LiDAR fusion → `/scene` | ⬜ chưa |
| 4 | AI ngôn ngữ tự nhiên | ⬜ chưa |
| 5 | Ngữ nghĩa / VLM | ⬜ chưa |

**Chưa có thay đổi mã nguồn nào.** Thay đổi runtime đã thực hiện trên Pi (không sửa file):
`date -u -s` (đặt giờ), `docker restart mecanum_hardware_gateway`.

---

## 2. Đang làm (claim)

| Agent | Khu vực | Từ | Hết hạn |
|---|---|---|---|
| _(trống)_ | — | — | — |

---

## 3. Kết quả đo mới nhất (2026-11-10 15:30–16:05)

| Hạng mục | Trước | Sau | Ghi chú |
|---|---|---|---|
| Giờ Pi | `2026-11-04` (−6 ngày) | `2026-11-10` đúng | đặt tay, **chưa có NTP** |
| DDS: `ros2 node list` (laptop) | rỗng | 6 node Pi | `/hardware_bridge`, `/icm20948`, `/joy_node`, `/mit_control_server`, `/scan_throttle`, `/sllidar_node` |
| DDS: `ros2 topic list` (laptop) | rỗng | chỉ `/rosout`, `/parameter_events` | **SPDP chạy, SEDP không qua được discovery server** |
| LiDAR | không publish | **720 mẫu/scan, 10 Hz, `scan_throttle` 7 Hz** | xác nhận bằng log `First LiDAR scan received` |
| ESP32 | — | khởi tạo OK, STOP, telemetry 20 Hz | log `hardware_bridge` |
| STM32 | — | khởi tạo OK, watchdog 300 ms | log `hardware_bridge` |
| ICM-20948 | — | `WHO_AM_I=0xEA`, hiệu chuẩn xong | gyro bias `[-0.909, 0.578, 0.225]` °/s |
| Camera | không ra frame | **vẫn 0 byte** | xem `docs/CAMERA_DIAGNOSIS.md` |
| Pi temp / throttled | 41 °C · `0x0` | 41 °C · `0x0` | ổn |

### Chẩn đoán camera (tóm tắt)

Trên dây USB, endpoint video chỉ trả **header UVC 12 byte, payload 0** ở mọi độ phân giải
và cả 2 pixel format. Đã loại trừ: DDS/tunnel, driver, autosuspend, audio interface,
trạng thái USB kẹt. Còn lại: **nguồn hub / cáp / camera hỏng** → cần thử vật lý.
Chi tiết + lệnh kiểm tra: `docs/CAMERA_DIAGNOSIS.md`.

---

## 4. Blocker

1. 🔴 **Camera không xuất dữ liệu** — chờ user thử: cổng USB3 trực tiếp → laptop Windows
   → hub có nguồn. Đây là điều kiện tiên quyết của Phase 1.
2. 🟠 **SEDP của Fast DDS không tới laptop** qua discovery server (`10.200.0.1:11812`):
   thấy node nhưng không thấy topic. Cần chọn: sửa cấu hình discovery server, hoặc bỏ
   discovery server và dùng `initialPeers` unicast (`10.200.0.1` ⇄ `10.200.0.2`).
3. 🟠 **Đồng hồ Pi không bền** — không có RTC, không có `fake-hwclock`, không NTP.
   Khởi động lại là lệch giờ lại → DDS lại chết. Cần NTP (Pi → `10.200.0.1`).
4. 🟠 **Route `192.168.137.67/32 via tun0`** vẫn còn: mọi traffic (kể cả video) bị nhốt
   vào tunnel TCP.
5. 🟡 **`mecanum-web-teleop.service`** lỗi, restart loop (chưa xử lý).
6. 🟡 **Docker**: 51 image / 12 GB reclaimable, log không rotate (chưa xử lý).
7. 🟡 Pi **không có internet** (hotspot không chia sẻ mạng) → không `apt install` được
   `ustreamer`/`chrony`; phải tải `.deb` từ laptop rồi scp.

---

## 5. Việc tiếp theo

1. **User**: thử 3 bước vật lý cho camera (`docs/CAMERA_DIAGNOSIS.md` mục 4).
2. Chốt hướng DDS: sửa discovery server hay chuyển `initialPeers`.
3. NTP bền cho Pi (ưu tiên: SNTP server user-level trên laptop cổng cao + `chrony` trên Pi
   vì `systemd-timesyncd` không nhận cổng tuỳ ý).
4. Phase 1: `ustreamer` (scp `.deb` từ laptop), bỏ route `/32`, MTU `tun0` 1400, 5 GHz.
5. Dọn Docker + tắt `mecanum-web-teleop.service`.

---

## 6. Ghi chú vận hành

- `ros2 topic list` trên WSL cần `--spin-time 5` (hoặc hơn) mới thấy topic cục bộ;
  không có `--spin-time` thì graph gần như luôn rỗng dù DDS vẫn chạy.
- Container dùng `ROS_DISCOVERY_SERVER=10.200.0.1:11812` +
  `FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds/pi.xml`.
- Tunnel là **SSH layer-3** (`ssh -w 0:0`); UDP và ICMP đi qua được (đã kiểm chứng),
  nhưng burst UDP lớn thì rơi gói — đây là lý do tách media plane.
- Không sửa file trên Pi; sửa trên laptop rồi `scripts/deploy_to_pi.sh`.
- Chỉ chạy **một** `app.py` và **một** chủ sở hữu `map→odom` tại một thời điểm.
